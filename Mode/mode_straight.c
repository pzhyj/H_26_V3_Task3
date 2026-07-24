/**
 * @file    mode_straight.c
 * @brief   M1: 直线行驶 (科目二) — PID速度闭环 + 陀螺仪航向锁定
 *
 * 目标: 精确行驶指定距离 (默认 200cm)
 * 控制: 速度PID (内环) + 航向PID (外环, 陀螺仪)
 * 保护: 失速检测, 跑偏保护, 超时保护
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/heading_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"

/* ---- 模式参数 ---- */
#define STRAIGHT_TARGET_DIST_CM     200.0f   /* 目标距离 (cm) */
#define STRAIGHT_TARGET_SPEED_CM_S  30.0f    /* 目标速度 (cm/s) */
#define STRAIGHT_BASE_PWM           350      /* 基准 PWM */
#define STRAIGHT_TIMEOUT_S          15.0f    /* 超时 (秒) */
#define STRAIGHT_YAW_LIMIT_DEG      30.0f    /* 偏航保护阈值 (度) */
#define STRAIGHT_STALL_MS           500      /* 失速检测 (ms) */

static DualSpeedController g_speed_ctrl;
static HeadingController  g_heading_ctrl;
static float  g_elapsed_s;
static int32_t g_target_distance_mm;
static uint32_t g_last_encoder_time_ms;  /* 上次有编码器的时刻 */

static void init(void)
{
    /* 初始化控制器 */
    Speed_Init(&g_speed_ctrl, STRAIGHT_BASE_PWM);
    Speed_SetTarget(&g_speed_ctrl, STRAIGHT_TARGET_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);

    Heading_Init(&g_heading_ctrl);
    Heading_Lock(&g_heading_ctrl, g_yaw);  /* 锁定当前航向 */
    Heading_SetEnabled(&g_heading_ctrl, 1);

    g_elapsed_s = 0.0f;
    g_target_distance_mm = (int32_t)(STRAIGHT_TARGET_DIST_CM * 10.0f);
    g_last_encoder_time_ms = g_sys_time_ms;

    /* LCD 显示 */
    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M1:STRAIGHT  [▶]", BLACK, WHITE);
    LCD_ShowString(0, 48, "Tgt: 200cm  30cm/s", BLACK, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=STOP     ", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;
    float heading_diff;

    g_elapsed_s += dt;

    /* 更新编码器数据到速度控制器 */
    int32_t left_delta  = g_enc_left_pulses;
    int32_t right_delta = g_enc_right_pulses;

    /* 检测失速 */
    if (left_delta > 0 || right_delta > 0) {
        g_last_encoder_time_ms = g_sys_time_ms;
    }

    Speed_UpdateEncoders(&g_speed_ctrl, left_delta, right_delta, 1, 1);

    /* 航向 PID 计算 */
    heading_diff = Heading_Compute(&g_heading_ctrl, g_yaw, dt);

    /* 融合航向修正到速度目标 */
    float base_speed = STRAIGHT_TARGET_SPEED_CM_S;
    float speed_diff_mm_s = heading_diff;  /* 单位已是 mm/s */
    float left_target  = base_speed + speed_diff_mm_s / 20.0f;  /* 缩放 */
    float right_target = base_speed - speed_diff_mm_s / 20.0f;
    Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);

    /* 速度 PID 计算 */
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

    /* 驱动电机 */
    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* LCD 更新 (每 200ms) */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        int32_t dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);
        snprintf(buf, 32, "Dist:%3d/%3d cm   ",
            (int)(dist_mm / 10), (int)STRAIGHT_TARGET_DIST_CM);
        LCD_ShowString(0, 16, buf, BLACK, WHITE);

        snprintf(buf, 32, "Yaw:%+5.1f Err:%+4.1f",
            g_yaw, Heading_GetError(&g_heading_ctrl));
        LCD_ShowString(0, 32, buf, BLACK, WHITE);

        snprintf(buf, 32, "PWM L:%3d R:%3d  ",
            (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);

        snprintf(buf, 32, "Spd:%.0f/%.0f cm/s ",
            Speed_GetLeftSpeed_x10(&g_speed_ctrl) / 10.0f,
            Speed_GetRightSpeed_x10(&g_speed_ctrl) / 10.0f);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    int32_t dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);

    /* 到达目标距离 */
    if (dist_mm >= g_target_distance_mm) {
        return 1;
    }

    /* 超时 */
    if (g_elapsed_s > STRAIGHT_TIMEOUT_S) {
        return 1;
    }

    /* 跑偏保护 */
    float yaw_err = Heading_GetError(&g_heading_ctrl);
    if (yaw_err > STRAIGHT_YAW_LIMIT_DEG || yaw_err < -STRAIGHT_YAW_LIMIT_DEG) {
        return 1;
    }

    /* 失速保护 */
    if (g_sys_time_ms - g_last_encoder_time_ms > STRAIGHT_STALL_MS) {
        return 1;
    }

    return 0;
}

static void stop(void)
{
    Speed_Stop(&g_speed_ctrl);
    Heading_SetEnabled(&g_heading_ctrl, 0);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
    LCD_ShowString(0, 144, "M1:DONE / STOP  ", BLACK, WHITE);
}

const ModeInterface mode_straight = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M1:STRAIGHT",
};
