/**
 * @file    mode_s_curve.c
 * @brief   M3: S弯曲线行驶 (科目二) — 编码器距离 + MPU6050 航向序列
 *
 * 策略:
 *   不使用灰度传感器, 纯靠编码器计距 + 陀螺仪航向 PID 完成 S 弯。
 *   S 弯分为 4 段, 每段设定目标航向, 由航向 PID 驱动转弯:
 *     Phase 0 (  0 -  80cm): 直行 (锁定初始航向)
 *     Phase 1 ( 80 - 160cm): 左转 45°
 *     Phase 2 (160 - 240cm): 右转 90° (到初始+45°)
 *     Phase 3 (240 - 300cm): 回正 (锁定初始航向)
 *
 * 控制: 速度 PID (内环) + 航向 PID (外环)
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/heading_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"

/* ---- 模式参数 ---- */
#define SC_SPEED_CM_S         25.0f    /* 目标速度 (cm/s) */
#define SC_BASE_PWM           400      /* 基准 PWM */
#define SC_TOTAL_DIST_CM      300      /* 总行驶距离 (cm) */
#define SC_TIMEOUT_S          25.0f    /* 超时 (秒) */
#define SC_TURN_ANGLE_DEG     45.0f    /* 转弯角度 */

/* S 弯各段配置 */
typedef struct {
    int32_t dist_mm;      /* 段起始距离 (mm) */
    float   target_yaw;   /* 目标偏航角 (相对初始) */
} SCurveSegment;

static const SCurveSegment g_segments[] = {
    {    0,   0.0f },   /* Phase 0: 直行 */
    {  800, -45.0f },   /* Phase 1: 左转 45° */
    { 1600,  45.0f },   /* Phase 2: 右转 90° (相对初始 +45°) */
    { 2400,   0.0f },   /* Phase 3: 回正 */
};
#define SC_NUM_SEGMENTS  (sizeof(g_segments) / sizeof(g_segments[0]))

static DualSpeedController g_speed_ctrl;
static HeadingController  g_heading_ctrl;
static float    g_elapsed_s;
static float    g_initial_yaw;         /* 初始偏航角 */
static uint8_t  g_current_seg;         /* 当前段索引 */
static int32_t  g_total_dist_mm;       /* 总距离 (mm) */
static uint32_t g_last_encoder_ms;

static void _SetPhaseHeading(uint8_t seg_idx)
{
    if (seg_idx < SC_NUM_SEGMENTS) {
        float target = g_initial_yaw + g_segments[seg_idx].target_yaw;
        Heading_SetTarget(&g_heading_ctrl, target);
    }
}

static void init(void)
{
    /* 初始化控制器 */
    Speed_Init(&g_speed_ctrl, SC_BASE_PWM);
    Speed_SetTarget(&g_speed_ctrl, SC_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);

    Heading_Init(&g_heading_ctrl);
    g_initial_yaw = g_yaw;
    Heading_Lock(&g_heading_ctrl, g_initial_yaw);
    Heading_SetEnabled(&g_heading_ctrl, 1);

    g_elapsed_s    = 0.0f;
    g_current_seg  = 0;
    g_total_dist_mm = 0;
    g_last_encoder_ms = g_sys_time_ms;

    /* LCD 显示 */
    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M3:S-CURVE   [▶]", BLACK, WHITE);
    LCD_ShowString(0, 32, "Enc+Gyro S-Curve ", BLACK, WHITE);
    LCD_ShowString(0, 48, "Ph:0/4  Straight ", BLACK, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=STOP     ", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;
    float heading_diff;

    g_elapsed_s += dt;

    /* 编码器更新到速度控制器 */
    int32_t left_delta  = g_enc_left_delta;
    int32_t right_delta = g_enc_right_delta;

    if (left_delta > 0 || right_delta > 0) {
        g_last_encoder_ms = g_sys_time_ms;
    }

    Speed_UpdateEncoders(&g_speed_ctrl, left_delta, right_delta, 1, 1);
    g_total_dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);

    /* 段切换: 根据累计距离决定当前航向目标 */
    uint8_t new_seg = g_current_seg;
    for (uint8_t i = SC_NUM_SEGMENTS - 1; i > g_current_seg; i--) {
        if (g_total_dist_mm >= g_segments[i].dist_mm) {
            new_seg = i;
            break;
        }
    }
    /* 也检查下一段 */
    if (g_current_seg + 1 < SC_NUM_SEGMENTS &&
        g_total_dist_mm >= g_segments[g_current_seg + 1].dist_mm) {
        new_seg = g_current_seg + 1;
    }

    if (new_seg != g_current_seg) {
        g_current_seg = new_seg;
        _SetPhaseHeading(g_current_seg);
    }

    /* 航向 PID 计算 */
    heading_diff = Heading_Compute(&g_heading_ctrl, g_yaw, dt);

    /* 融合航向修正 (mm/s → cm/s 需 /10) */
    float base_speed = SC_SPEED_CM_S;
    float left_target  = base_speed + heading_diff / 10.0f;
    float right_target = base_speed - heading_diff / 10.0f;

    /* 限幅 */
    if (left_target  < 5.0f)  left_target  = 5.0f;
    if (right_target < 5.0f)  right_target = 5.0f;
    if (left_target  > 45.0f) left_target  = 45.0f;
    if (right_target > 45.0f) right_target = 45.0f;

    Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);

    /* 速度 PID */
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

        snprintf(buf, 32, "Dist:%3d/%3d cm  ",
            (int)(g_total_dist_mm / 10), (int)SC_TOTAL_DIST_CM);
        LCD_ShowString(0, 16, buf, BLACK, WHITE);

        const char *phase_names[] = {"Straight", "Left 45", "Right45", "Return "};
        snprintf(buf, 32, "Ph:%d/4 %s  ",
            (int)g_current_seg,
            g_current_seg < 4 ? phase_names[g_current_seg] : "Done  ");
        LCD_ShowString(0, 48, buf, BLACK, WHITE);

        snprintf(buf, 32, "Y:%+5.1f T:%+4.1f  ",
            g_yaw, Heading_GetError(&g_heading_ctrl));
        LCD_ShowString(0, 64, buf, BLACK, WHITE);

        snprintf(buf, 32, "PWM L:%3d R:%3d  ",
            (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);

        snprintf(buf, 32, "Spd:%.0f/%.0f cm/s",
            Speed_GetLeftSpeed_x10(&g_speed_ctrl) / 10.0f,
            Speed_GetRightSpeed_x10(&g_speed_ctrl) / 10.0f);
        LCD_ShowString(0, 96, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    /* 到达总距离 */
    if (g_total_dist_mm >= (int32_t)(SC_TOTAL_DIST_CM * 10)) {
        return 1;
    }

    /* 超时 */
    if (g_elapsed_s > SC_TIMEOUT_S) {
        return 1;
    }

    /* 失速保护 */
    if (g_sys_time_ms - g_last_encoder_ms > 500) {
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
    LCD_ShowString(0, 144, "M3:DONE         ", BLACK, WHITE);
}

const ModeInterface mode_s_curve = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M3:S-CURVE",
};
