/**
 * @file    mode_circle.c
 * @brief   M7: 顺时针圆弧行驶 — R=50cm, 3 圈, 每圈完成 PB22 LED 亮 3 秒
 *
 * 用户可直接修改 ARC_RADIUS_CM 调整半径。
 *
 * 差速底盘圆弧运动学:
 *   ω = v / R  (角速度)
 *   vL = v × (1 - W/(2R))  内轮 (顺时针时右轮)
 *   vR = v × (1 + W/(2R))  外轮 (顺时针时左轮)
 *
 * LED: 复用 PB22。圆弧完成→强制常亮 3 秒→恢复闪烁。
 *      通过全局标志 g_led_override 通知 main 循环暂停 LED 闪烁。
 */

#include "mode_common.h"
#include "../Control/motion_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include "ti_msp_dl_config.h"
#include <math.h>

/* ═══════════════════════════════════════════════════════════════
 *  用户可修改参数
 * ═══════════════════════════════════════════════════════════════ */
#define ARC_RADIUS_CM           50.0f   /* 圆弧半径 (cm) */
/* ═══════════════════════════════════════════════════════════════ */

/** 圆弧线速度 (cm/s) — 沿圆周行驶的线速度
 *  调大: 画圆更快; 调小: 更精确的圆形轨迹
 *  推荐范围: 20~40 */
#define ARC_SPEED               35.0f
#define ARC_CYCLES              3       /* 重复圈数 */
#define ARC_LED_ON_MS           3000    /* LED 亮 3 秒 */
#define ARC_TIMEOUT_S           120.0f

/* 全局 LED 覆盖标志 — main.c 检查此标志暂停闪烁 */
volatile uint8_t g_led_override = 0;

static MotionController g_mc;
static uint8_t  g_cycle;          /* 0~2 */
static float    g_elapsed_s;
static uint32_t g_led_start_ms;
static uint8_t  g_led_phase;      /* 0=行驶中, 1=LED亮 */
static float    g_circle_start_yaw;
static uint8_t  g_cmd_started;

static void init(void)
{
    Motion_Init(&g_mc);
    Motion_ResetOdom(&g_mc, g_yaw);

    g_cycle           = 0;
    g_elapsed_s       = 0.0f;
    g_led_phase       = 0;  /* 先行驶 */
    g_cmd_started     = 0;
    g_led_override    = 0;

    /* 确保 LED 初始为灭 (让 main 循环控制) */
    DL_GPIO_setPins(LEDB_PORT, LEDB_PIN_22_PIN);  /* LED OFF */

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M7:CIRCLE [▶]  ", BLACK, WHITE);
    char buf[32];
    snprintf(buf, 32, "R=%.0fcm CW x%d  ",
        ARC_RADIUS_CM, ARC_CYCLES);
    LCD_ShowString(0, 16, buf, BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;
    g_elapsed_s += dt;

    /* LED 阶段处理 */
    if (g_led_phase == 1) {
        /* LED 常亮中, 电机停止 */
        Motor_Stop();
        g_pwm_left  = 0;
        g_pwm_right = 0;

        if (g_sys_time_ms - g_led_start_ms > ARC_LED_ON_MS) {
            /* LED 灭, 恢复 main 循环控制 */
            DL_GPIO_setPins(LEDB_PORT, LEDB_PIN_22_PIN);  /* LED OFF */
            g_led_override = 0;

            g_cycle++;
            if (g_cycle >= ARC_CYCLES) {
                /* 全部完成 */
                return;
            }
            /* 下一圈 */
            g_led_phase   = 0;
            g_cmd_started = 0;
        }
        return;
    }

    /* 行驶阶段 */
    uint8_t cmd_done = Motion_Update(&g_mc, dt, g_yaw,
        g_enc_left_delta, g_enc_right_delta, &pwm_a, &pwm_b);

    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b,
            Motion_GetDirA(&g_mc), Motion_GetDirB(&g_mc));
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    if (g_cycle >= ARC_CYCLES) return;

    /* 启动圆弧指令 */
    if (!g_cmd_started) {
        g_circle_start_yaw = g_yaw;
        /* 顺时针: 负半径 = 顺时针 */
        Motion_ArcCircle(&g_mc, -ARC_RADIUS_CM, ARC_SPEED);
        g_cmd_started = 1;
    }

    /* 检测完成: |ΔYaw| >= 355° */
    float dyaw = g_yaw - g_circle_start_yaw;
    while (dyaw >  180.0f) dyaw -= 360.0f;
    while (dyaw < -180.0f) dyaw += 360.0f;

    if (fabsf(dyaw) >= 355.0f || cmd_done) {
        /* 一圈完成 → 进入 LED 阶段 */
        g_led_phase      = 1;
        g_led_start_ms   = g_sys_time_ms;
        g_led_override   = 1;
        /* LED ON */
        DL_GPIO_clearPins(LEDB_PORT, LEDB_PIN_22_PIN);
        Motion_Stop(&g_mc);
        Motor_Stop();
        g_pwm_left  = 0;
        g_pwm_right = 0;
    }

    /* LCD */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        snprintf(buf, 32, "Cycle:%d/%d R=%.0fcm",
            (int)g_cycle + 1, ARC_CYCLES, ARC_RADIUS_CM);
        LCD_ShowString(0, 32, buf, BLACK, WHITE);
        snprintf(buf, 32, "DYaw:%+6.0f deg    ", dyaw);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);
        snprintf(buf, 32, "Yaw:%+6.0f deg     ", g_yaw);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);
        snprintf(buf, 32, "PWM L:%3d R:%3d    ", (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    if (g_cycle >= ARC_CYCLES && g_led_phase == 0) return 1;
    if (g_elapsed_s > ARC_TIMEOUT_S) return 1;
    return 0;
}

static void stop(void)
{
    Motion_Stop(&g_mc);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
    g_led_override = 0;
    DL_GPIO_setPins(LEDB_PORT, LEDB_PIN_22_PIN);  /* LED OFF */
    LCD_ShowString(0, 112, "CIRCLE STOPPED   ", BLACK, WHITE);
}

const ModeInterface mode_circle = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M7:CIRCLE",
};
