/**
 * @file    mode_straight.c
 * @brief   M1: 直线行驶 — 纯速度 PID（航向 PID 已禁用）
 *
 * 当前策略: 仅使用双轮独立速度 PID，
 *   左右轮设相同的目标速度，依赖机械对称性跑直线。
 *   航向 PID 禁用原因: MPU6050 DMP Yaw 会持续漂移（无磁力计），
 *   直接用累积 Yaw 做航向 PID 会越纠越偏。
 *   后续可改为角速率 PID（参考工程已验证）。
 *
 * 控制: Speed PID (双轮独立)
 * 目标: 精确行驶指定距离
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"

/* ---- 模式参数 ---- */
#define STRAIGHT_TARGET_DIST_CM     200.0f
#define STRAIGHT_TARGET_SPEED_CM_S  40.0f   /* 对齐参考工程 40cm/s */
#define STRAIGHT_BASE_PWM           600     /* 前馈基准 (0-999 ≈60%占空比) */
#define STRAIGHT_TIMEOUT_S          15.0f
#define STRAIGHT_STALL_MS           500

static DualSpeedController g_speed_ctrl;
static float    g_elapsed_s;
static int32_t  g_target_distance_mm;
static uint32_t g_last_encoder_ms;

static void init(void)
{
    char buf[32];

    /* 速度控制器 — 纯速度 PID, 不依赖航向 */
    Speed_Init(&g_speed_ctrl, STRAIGHT_BASE_PWM);
    Speed_SetTarget(&g_speed_ctrl, STRAIGHT_TARGET_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);

    g_elapsed_s         = 0.0f;
    g_target_distance_mm = (int32_t)(STRAIGHT_TARGET_DIST_CM * 10.0f);
    g_last_encoder_ms   = g_sys_time_ms;

    /* LCD 标题 */
    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M1:STRAIGHT   [▶]", BLACK, WHITE);
    snprintf(buf, 32, "Tgt: %dcm %dcm/s ",
        (int)STRAIGHT_TARGET_DIST_CM, (int)STRAIGHT_TARGET_SPEED_CM_S);
    LCD_ShowString(0, 16, buf, BLACK, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=STOP     ", BLACK, WHITE);
    LCD_ShowString(0, 144, "SPEED ONLY (NO YAW)", GRAY, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;

    g_elapsed_s += dt;

    /* 编码器 → 速度控制器 */
    int32_t left_delta  = g_enc_left_delta;
    int32_t right_delta = g_enc_right_delta;

    if (left_delta > 0 || right_delta > 0) {
        g_last_encoder_ms = g_sys_time_ms;
    }

    Speed_UpdateEncoders(&g_speed_ctrl, left_delta, right_delta, 1, 1);

    /* 纯速度 PID — 无航向修正, 左右轮同目标速度 */
    float base_speed = STRAIGHT_TARGET_SPEED_CM_S;
    Speed_SetDifferential(&g_speed_ctrl, base_speed, base_speed);

    /* 速度 PID */
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

    /* 驱动电机 */
    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* LCD 刷新 (每 200ms) */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        int32_t dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);

        snprintf(buf, 32, "Dist: %3d/%3d cm  ",
            (int)(dist_mm / 10), (int)STRAIGHT_TARGET_DIST_CM);
        LCD_ShowString(0, 32, buf, BLACK, WHITE);

        snprintf(buf, 32, "PWM L:%3d R:%3d   ",
            (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);

        snprintf(buf, 32, "Spd %.0f/%.0f cm/s ",
            Speed_GetLeftSpeed_x10(&g_speed_ctrl) / 10.0f,
            Speed_GetRightSpeed_x10(&g_speed_ctrl) / 10.0f);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);

        snprintf(buf, 32, "T:%.1fs           ", g_elapsed_s);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);

        snprintf(buf, 32, "Yaw:%.0f (Disp)    ", g_yaw);
        LCD_ShowString(0, 96, buf, GRAY, WHITE);
    }
}

static uint8_t is_done(void)
{
    int32_t dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);

    if (dist_mm >= g_target_distance_mm)   return 1;
    if (g_elapsed_s > STRAIGHT_TIMEOUT_S) return 1;

    /* 失速保护 */
    if (g_sys_time_ms - g_last_encoder_ms > STRAIGHT_STALL_MS)
        return 1;

    return 0;
}

static void stop(void)
{
    Speed_Stop(&g_speed_ctrl);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
    LCD_ShowString(0, 144, "M1: DONE / STOP ", BLACK, WHITE);
}

const ModeInterface mode_straight = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M1:STRAIGHT",
};
