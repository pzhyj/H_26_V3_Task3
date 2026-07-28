/**
 * @file    mode_pwm_calibrate.c
 * @brief   M9: PWM 线性模型标定 — 固定PWM→测稳态速度→线性回归
 *
 * 原理:
 *   BASE_PWM = PWM_OFFSET + PWM_SLOPE × speed(cm/s)
 *   反过来: speed = (PWM - PWM_OFFSET) / PWM_SLOPE
 *   做线性回归 speed = a × PWM + b
 *   则: PWM_OFFSET = -b/a, PWM_SLOPE = 1/a
 *
 * 测试流程:
 *   PWM 200→300→400→500→600→700
 *   每步: 等 2s 稳定, 采 1s (100样本) 取平均速度
 *   LCD 显示 PWM→Speed 表和回归结果
 */

#include "mode_common.h"
#include "../BSP/motor.h"
#include "../BSP/encoder.h"
#include "../BSP/lcd_st7735s.h"

/* ---- 测试参数 ---- */
#define CAL_PWM_START       200
#define CAL_PWM_STEP        100
#define CAL_PWM_STEPS       6       /* 200~700 */
#define CAL_SETTLE_MS       2000    /* 稳定等待时间 */
#define CAL_SAMPLE_MS       1000    /* 采样持续时间 */
#define CAL_SAMPLE_COUNT    100     /* 采样点数 (100次×10ms=1s) */

static float g_speeds_l[CAL_PWM_STEPS];  /* 左轮各PWM平均速度 */
static float g_speeds_r[CAL_PWM_STEPS];  /* 右轮各PWM平均速度 */
static int   g_current_step;             /* 当前测试步 0~5 */
static uint8_t g_phase;                  /* 0=稳定, 1=采样, 2=完成 */
static uint32_t g_phase_start_ms;
static int   g_sample_idx;
static float g_sample_sum_l, g_sample_sum_r;
static float g_pwm_offset_l, g_pwm_slope_l;
static float g_pwm_offset_r, g_pwm_slope_r;

/* ---- 线性回归: y = a*x + b, 返回 a 和 b ---- */
static void LinReg(const float *x, const float *y, int n,
    float *a, float *b)
{
    float sx = 0, sy = 0, sxy = 0, sx2 = 0;
    int i;
    for (i = 0; i < n; i++) {
        sx  += x[i];
        sy  += y[i];
        sxy += x[i] * y[i];
        sx2 += x[i] * x[i];
    }
    float den = n * sx2 - sx * sx;
    if (fabsf(den) < 0.001f) { *a = 0; *b = 0; return; }
    *a = (n * sxy - sx * sy) / den;
    *b = (sy - (*a) * sx) / (float)n;
}

static void init(void)
{
    int i;
    for (i = 0; i < CAL_PWM_STEPS; i++) {
        g_speeds_l[i] = 0.0f;
        g_speeds_r[i] = 0.0f;
    }
    g_current_step   = 0;
    g_phase          = 0;  /* 稳定阶段 */
    g_phase_start_ms = 0;
    g_sample_idx     = 0;
    g_sample_sum_l   = 0.0f;
    g_sample_sum_r   = 0.0f;

    /* 启动第一步: PWM=200 */
    int16_t pwm = CAL_PWM_START + g_current_step * CAL_PWM_STEP;
    Motor_Set_Speed(pwm, pwm, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
    g_phase_start_ms = g_sys_time_ms;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M9:PWM CAL [▶]  ", BLACK, WHITE);
    LCD_ShowString(0, 16, "200→700 step100", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    (void)dt;  /* dt 由编码器增量驱动, 这里用固定 10ms 采样 */

    if (g_phase == 2) return;  /* 已完成 */

    int16_t cur_pwm = CAL_PWM_START + g_current_step * CAL_PWM_STEP;

    switch (g_phase) {
    case 0: /* 稳定等待 */
        if (g_sys_time_ms - g_phase_start_ms >= CAL_SETTLE_MS) {
            /* 开始采样 */
            g_phase = 1;
            g_sample_idx   = 0;
            g_sample_sum_l = 0.0f;
            g_sample_sum_r = 0.0f;
            g_phase_start_ms = g_sys_time_ms;
        }
        break;

    case 1: /* 采样 */
        {
            /* 计算左右轮即时速度 (cm/s) */
            float spd_l = (float)g_enc_left_delta
                        * ENCODER_MM_PER_PULSE / 10.0f / 0.01f;
            float spd_r = (float)g_enc_right_delta
                        * ENCODER_MM_PER_PULSE / 10.0f / 0.01f;
            g_sample_sum_l += spd_l;
            g_sample_sum_r += spd_r;
            g_sample_idx++;

            if (g_sample_idx >= CAL_SAMPLE_COUNT) {
                /* 采样完成, 记录平均速度 */
                g_speeds_l[g_current_step] = g_sample_sum_l
                    / (float)CAL_SAMPLE_COUNT;
                g_speeds_r[g_current_step] = g_sample_sum_r
                    / (float)CAL_SAMPLE_COUNT;

                /* 下一 PWM 或完成 */
                g_current_step++;
                if (g_current_step >= CAL_PWM_STEPS) {
                    /* 全部完成 → 线性回归 */
                    g_phase = 2;
                    Motor_Stop();

                    float pwm_vals[CAL_PWM_STEPS];
                    int i;
                    for (i = 0; i < CAL_PWM_STEPS; i++)
                        pwm_vals[i] = (float)(CAL_PWM_START + i * CAL_PWM_STEP);

                    float a_l, b_l, a_r, b_r;
                    LinReg(pwm_vals, g_speeds_l, CAL_PWM_STEPS, &a_l, &b_l);
                    LinReg(pwm_vals, g_speeds_r, CAL_PWM_STEPS, &a_r, &b_r);

                    /* speed = a*PWM + b → PWM_OFFSET = -b/a, SLOPE = 1/a */
                    if (fabsf(a_l) > 0.0001f) {
                        g_pwm_offset_l = -b_l / a_l;
                        g_pwm_slope_l  = 1.0f / a_l;
                    }
                    if (fabsf(a_r) > 0.0001f) {
                        g_pwm_offset_r = -b_r / a_r;
                        g_pwm_slope_r  = 1.0f / a_r;
                    }
                } else {
                    /* 下一 PWM */
                    g_phase = 0;
                    int16_t next_pwm = CAL_PWM_START
                        + g_current_step * CAL_PWM_STEP;
                    Motor_Set_Speed(next_pwm, next_pwm,
                        MOTOR_DIR_FWD, MOTOR_DIR_FWD);
                    g_phase_start_ms = g_sys_time_ms;
                }
            }
        }
        break;
    }

    /* ---- PWM 实时显示 (每 200ms) ---- */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;

        if (g_phase < 2) {
            /* 测试进行中 */
            snprintf(buf, 32, "PWM:%d step:%d/6    ",
                (int)cur_pwm, g_current_step + 1);
            LCD_ShowString(0, 32, buf, BLACK, WHITE);

            const char *phase_str = (g_phase == 0) ? "Settle..." : "Sample...";
            LCD_ShowString(0, 48, (char*)phase_str, BLACK, WHITE);

            /* 已完成的 PWM 速查 */
            int i;
            for (i = 0; i <= g_current_step && i < CAL_PWM_STEPS; i++) {
                if (g_speeds_l[i] > 0.01f) {
                    int y = 64 + i * 12;
                    if (y < 150) {
                        snprintf(buf, 32, "PWM%d L:%3.0f R:%3.0f",
                            (int)(CAL_PWM_START + i * CAL_PWM_STEP),
                            g_speeds_l[i], g_speeds_r[i]);
                        LCD_ShowString(0, y, buf,
                            (i == g_current_step - 1) ? RED : BLACK, WHITE);
                    }
                }
            }
        } else {
            /* 标定完成: 显示回归结果 */
            LCD_ShowString(0, 32, "=== CAL DONE ===   ", RED, WHITE);

            snprintf(buf, 32, "L:OFF=%.0f SLP=%.2f  ",
                g_pwm_offset_l, g_pwm_slope_l);
            LCD_ShowString(0, 48, buf, BLACK, WHITE);

            snprintf(buf, 32, "R:OFF=%.0f SLP=%.2f  ",
                g_pwm_offset_r, g_pwm_slope_r);
            LCD_ShowString(0, 64, buf, BLACK, WHITE);

            /* 推荐值 (左右平均) */
            float avg_off = (g_pwm_offset_l + g_pwm_offset_r) * 0.5f;
            float avg_slp = (g_pwm_slope_l + g_pwm_slope_r) * 0.5f;
            snprintf(buf, 32, "USE:OFF=%.0f SLP=%.2f",
                avg_off, avg_slp);
            LCD_ShowString(0, 80, buf, GREEN, WHITE);

            /* 各 PWM 速度表 */
            int i;
            for (i = 0; i < CAL_PWM_STEPS; i++) {
                int y = 96 + i * 10;
                if (y < 152) {
                    snprintf(buf, 32, "%d:L%.0f R%.0f  ",
                        (int)(CAL_PWM_START + i * CAL_PWM_STEP),
                        g_speeds_l[i], g_speeds_r[i]);
                    LCD_ShowString(0, y, buf, BLACK, WHITE);
                }
            }
        }
    }
}

static uint8_t is_done(void)
{
    return (g_phase == 2) ? 1 : 0;
}

static void stop(void)
{
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
    LCD_ShowString(0, 112, "CAL STOPPED       ", BLACK, WHITE);
}

const ModeInterface mode_pwm_calibrate = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M9:PWM CAL",
};
