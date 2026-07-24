/**
 * @file    mode_precise_stop.c
 * @brief   M5: 定点停车 (科目二) — 行驶至指定位置, 压黑线即停
 *
 * 策略:
 *   1. 中速前进, 编码器累计距离
 *   2. 灰度持续检测黑线
 *   3. 接近目标距离时减速
 *   4. 灰度检测到停止线 (全黑标记) → 立即停车
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/grayscale.h"

#define PS_CRUISE_SPEED     30.0f
#define PS_SLOW_SPEED        8.0f
#define PS_BASE_PWM         350
#define PS_SLOW_DIST_MM     200     /* 距目标 20cm 开始减速 */
#define PS_TARGET_DIST_MM   1500    /* 目标距离 150cm */
#define PS_TIMEOUT_S        12.0f

static DualSpeedController g_speed_ctrl;
static float g_elapsed_s;
static uint8_t g_slowing;

static void init(void)
{
    Speed_Init(&g_speed_ctrl, PS_BASE_PWM);
    Speed_SetTarget(&g_speed_ctrl, PS_CRUISE_SPEED);
    Speed_ResetDistance(&g_speed_ctrl);
    g_elapsed_s = 0.0f;
    g_slowing = 0;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M5:PREC-STOP [▶]", BLACK, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=STOP     ", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;
    int32_t dist;
    float target_speed;

    g_elapsed_s += dt;

    Speed_UpdateEncoders(&g_speed_ctrl,
        g_enc_left_pulses, g_enc_right_pulses, 1, 1);
    dist = Speed_GetAverageDistance(&g_speed_ctrl);

    /* 接近目标: 减速 */
    int32_t remaining = PS_TARGET_DIST_MM - dist;
    if (remaining < PS_SLOW_DIST_MM && !g_slowing) {
        g_slowing = 1;
    }

    if (g_slowing) {
        /* 线性减速 */
        target_speed = PS_SLOW_SPEED + (PS_CRUISE_SPEED - PS_SLOW_SPEED)
                       * (float)remaining / (float)PS_SLOW_DIST_MM;
        if (target_speed < 3.0f) target_speed = 3.0f;
    } else {
        target_speed = PS_CRUISE_SPEED;
    }

    Speed_SetTarget(&g_speed_ctrl, target_speed);
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* LCD */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        snprintf(buf, 32, "Dist:%3d/%3d cm %s",
            (int)(dist / 10), (int)(PS_TARGET_DIST_MM / 10),
            g_slowing ? "SLOW" : "FAST");
        LCD_ShowString(0, 16, buf, BLACK, WHITE);

        char line_buf[9];
        Grayscale_Visualize(g_gs_values, line_buf);
        snprintf(buf, 32, "GS:%s E:%4d  ", line_buf, (int)g_gs_position);
        LCD_ShowString(0, 32, buf, BLACK, WHITE);

        snprintf(buf, 32, "Spd:%.0f cm/s PWM:%d",
            target_speed, (int)pwm_a);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    /* 停止条件: 检测到全黑停止线 (5+通道黑) */
    if (g_gs_line_detected && g_gs_line_count >= 5) {
        return 1;
    }
    /* 或到达目标距离 */
    if (Speed_GetAverageDistance(&g_speed_ctrl) >= PS_TARGET_DIST_MM) {
        return 1;
    }
    if (g_elapsed_s > PS_TIMEOUT_S) return 1;
    return 0;
}

static void stop(void)
{
    Speed_Stop(&g_speed_ctrl);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
}

const ModeInterface mode_precise_stop = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M5:PREC-STOP",
};
