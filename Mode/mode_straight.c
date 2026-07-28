/**
 * @file    mode_straight.c
 * @brief   M1: 直线行驶 — 速度PID + 编码器航向纠正 (A方案)
 *
 * 航向纠正原理 (不依赖 MPU6050):
 *   1. 从编码器差速计算角速率: ω = (vR-vL)/轮距 [rad/s]
 *   2. P 控制器: 检测到转动 → 反向差速修正
 *   3. 无漂移: 编码器测的是实际转动, 不积分
 *
 * MPU6050 中断在 M1 期间关闭:
 *   - 消除 I2C 与编码器中断竞争 → 丢脉冲从 30% 降到可忽略
 *   - 航向纠正用编码器, 不需要陀螺仪
 *
 * 控制: Speed PID (内环) + 编码器角速率 P (外环)
 * 目标: 直线行驶指定距离
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include <math.h>

/* ---- 模式参数 ---- */
#define STRAIGHT_TARGET_DIST_CM     200.0f
#define STRAIGHT_TARGET_SPEED_CM_S  60.0f
#define STRAIGHT_TIMEOUT_S          15.0f
#define STRAIGHT_STALL_MS           500

/* ---- PWM 线性模型: BASE_PWM = PWM_OFFSET + PWM_SLOPE × 速度(cm/s) ---- */
/* ⚠️ JGB37-520 待标定: 以下值为 MG310 旧值, 需实测更新 */
#define PWM_OFFSET                  120     /* 静摩擦补偿 */
#define PWM_SLOPE                   9.1f    /* 每 cm/s 需要的 PWM */

/* ---- 编码器航向纠正参数 ---- */
#define TRACK_WIDTH_MM              220.0f
#define ENC_HEADING_KP              0.2f
#define ENC_HEADING_DEADZONE_DEG_S  3.0f    /* 高速段死区 */
#define ENC_HEADING_DEADZONE_LOW    8.0f    /* 低速段死区 (低速编码器噪声大) */
#define ENC_HEADING_MAX_CORRECTION  8.0f    /* 最大纠正量 cm/s (降低, 防低速振荡) */

/* ---- 左右轮动力平衡 ---- */
#define PWM_BALANCE_L_MINUS_R       -15     /* 负值=右轮偏强→减右轮PWM, 补偿右偏 */
#define PWM_RIGHT_FACTOR            0.93f   /* 右轮PWM系数: <1.0=减弱右轮 (配合BALANCE) */

/* ---- 终点减速: d_brake = v²/(2a), 剩余<刹车距→线性降速 ---- */
#define DECEL_CM_S2                 25.0f
#define MIN_SPEED_END_CM_S          18.0f   /* 最低末速度 (提高, 避免低速编码器噪声) */
#define HARD_BRAKE_DIST_MM          30.0f   /* 到达此距离直接刹停, 不做爬行 */

static DualSpeedController g_speed_ctrl;
static float    g_elapsed_s;
static int32_t  g_target_distance_mm;
static uint32_t g_last_encoder_ms;
static uint8_t  g_done_flag;
static uint8_t  g_stop_reason;
static float    g_enc_ang_vel;

static void init(void)
{
    char buf[32];

    /* BASE_PWM = OFFSET + SLOPE × 速度, 每个速度自动匹配 */
    int16_t dyn_pwm = (int16_t)(PWM_OFFSET
        + PWM_SLOPE * STRAIGHT_TARGET_SPEED_CM_S);
    Speed_Init(&g_speed_ctrl, dyn_pwm);
    Speed_SetTarget(&g_speed_ctrl, STRAIGHT_TARGET_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);

    g_elapsed_s          = 0.0f;
    g_target_distance_mm = (int32_t)(STRAIGHT_TARGET_DIST_CM * 10.0f);
    g_last_encoder_ms    = g_sys_time_ms;
    g_done_flag          = 0;
    g_enc_ang_vel        = 0.0f;

    /* 关闭 MPU6050 中断 — 编码器航向纠正不需要陀螺仪,
     * 消除 I2C 竞争 → 编码器脉冲不丢失 */
    DL_GPIO_clearInterruptStatus(GPIOA, MPU6050_INT_PIN_PIN);
    DL_GPIO_disableInterrupt(GPIOA, MPU6050_INT_PIN_PIN);

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M1:STRAIGHT   [▶]", BLACK, WHITE);
    snprintf(buf, 32, "Tgt: %dcm %dcm/s ",
        (int)STRAIGHT_TARGET_DIST_CM, (int)STRAIGHT_TARGET_SPEED_CM_S);
    LCD_ShowString(0, 16, buf, BLACK, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=STOP     ", BLACK, WHITE);
    LCD_ShowString(0, 144, "ENC HDG (NO MPU) ", GRAY, WHITE);
}

static void update(float dt)
{
    if (g_done_flag) { Motor_Stop(); return; }

    char buf[32];
    int16_t pwm_a, pwm_b;

    g_elapsed_s += dt;

    /* ---- 1. 编码器 → 速度控制器 ---- */
    int32_t left_delta  = g_enc_left_delta;
    int32_t right_delta = g_enc_right_delta;

    if (left_delta > 0 || right_delta > 0) {
        g_last_encoder_ms = g_sys_time_ms;
    }

    Speed_UpdateEncoders(&g_speed_ctrl, left_delta, right_delta, 1, 1);

    /* ---- 2. 编码器航向纠正 ----
     * 原理: ω = (vR - vL) / 轮距
     *   vR > vL → 车右偏(逆时针) → ω > 0
     *   P 纠正: 右轮减速, 左轮加速 → 抵消转动
     *
     * 低速时编码器脉冲稀疏 (~2个/周期), 测速噪声大,
     * 死区从 3→8 deg/s 防止噪声引起的错误纠正 */
    float base_speed = STRAIGHT_TARGET_SPEED_CM_S;
    float vL = (float)Speed_GetLeftSpeed_x10(&g_speed_ctrl) / 10.0f;
    float vR = (float)Speed_GetRightSpeed_x10(&g_speed_ctrl) / 10.0f;
    float v_diff_mm_s = (vR - vL) * 10.0f;
    float ang_vel_deg_s = v_diff_mm_s / TRACK_WIDTH_MM * 57.29578f;

    /* 动态死区: 低速段放宽, 避免噪声触发错误纠正 */
    float deadzone = (base_speed < 25.0f)
        ? ENC_HEADING_DEADZONE_LOW : ENC_HEADING_DEADZONE_DEG_S;

    float correction;
    if (fabsf(ang_vel_deg_s) < deadzone) {
        correction = 0.0f;
    } else {
        correction = ENC_HEADING_KP * ang_vel_deg_s;
    }
    if (correction >  ENC_HEADING_MAX_CORRECTION) correction =  ENC_HEADING_MAX_CORRECTION;
    if (correction < -ENC_HEADING_MAX_CORRECTION) correction = -ENC_HEADING_MAX_CORRECTION;

    g_enc_ang_vel = ang_vel_deg_s;

    /* ---- 终点减速: 接近目标时线性降速 ----
     * 刹车距 d = v²/(2a). 剩余 < d 时速度 = 目标 × (剩余/d) */
    int32_t dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);
    int32_t remaining_mm = g_target_distance_mm - dist_mm;
    float braking_dist_cm = (base_speed * base_speed)
                          / (2.0f * DECEL_CM_S2);
    float braking_dist_mm = braking_dist_cm * 10.0f;

    /* 硬刹车: 剩余不足 3cm → 直接刹停, 避免低速爬行跑偏 */
    if (remaining_mm > 0 && remaining_mm < HARD_BRAKE_DIST_MM) {
        Motor_Stop();
        g_done_flag = 1;
        g_stop_reason = 0;
        return;
    }

    if (remaining_mm > 0 && (float)remaining_mm < braking_dist_mm) {
        float ratio = (float)remaining_mm / braking_dist_mm;
        base_speed = base_speed * ratio;
        if (base_speed < MIN_SPEED_END_CM_S)
            base_speed = MIN_SPEED_END_CM_S;
    }

    /* BASE_PWM: 左轮用平衡偏移, 右轮用系数补偿
     * PWM_BALANCE_L_MINUS_R<0 → 减右轮, 补偿JGB37-520右轮偏强
     * PWM_RIGHT_FACTOR=0.93 → 右轮BASE_PWM打93折 */
    int16_t cur_pwm = (int16_t)(PWM_OFFSET + PWM_SLOPE * base_speed);
    g_speed_ctrl.left.base_pwm  = cur_pwm - PWM_BALANCE_L_MINUS_R;
    g_speed_ctrl.right.base_pwm = (int16_t)(cur_pwm * PWM_RIGHT_FACTOR);

    float left_target  = base_speed + correction;
    float right_target = base_speed - correction;
    if (left_target  < 5.0f)  left_target  = 5.0f;
    if (right_target < 5.0f)  right_target = 5.0f;
    if (left_target  > 50.0f) left_target  = 50.0f;
    if (right_target > 50.0f) right_target = 50.0f;

    Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);

    /* ---- 3. 速度 PID ---- */
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

    /* ---- 4. 驱动电机 ---- */
    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* ---- 5. LCD 刷新 (每 200ms) ---- */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;

        snprintf(buf, 32, "Dist %3d/%3d R%3dcm",
            (int)(dist_mm / 10), (int)STRAIGHT_TARGET_DIST_CM,
            (int)(remaining_mm / 10));
        LCD_ShowString(0, 32, buf, BLACK, WHITE);

        snprintf(buf, 32, "PWM L:%3d R:%3d   ",
            (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);

        snprintf(buf, 32, "Spd %.0f/%.0f cm/s ",
            vL, vR);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);

        snprintf(buf, 32, "AngVel %+5.1f deg/s", g_enc_ang_vel);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);

        snprintf(buf, 32, "Corr %+5.1f cm/s  ", correction);
        LCD_ShowString(0, 96, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    int32_t dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);

    if (dist_mm >= g_target_distance_mm)   { g_stop_reason = 0; return 1; }
    if (g_elapsed_s > STRAIGHT_TIMEOUT_S)  { g_stop_reason = 1; return 1; }
    if (g_sys_time_ms - g_last_encoder_ms > STRAIGHT_STALL_MS)
                                           { g_stop_reason = 2; return 1; }
    return 0;
}

static void stop(void)
{
    char buf[32];
    int32_t dist_mm;

    g_done_flag = 1;
    Speed_Stop(&g_speed_ctrl);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;

    /* 恢复 MPU6050 中断 */
    DL_GPIO_enableInterrupt(GPIOA, MPU6050_INT_PIN_PIN);

    dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);
    snprintf(buf, 32, "Dist: %3d/%3d cm  ",
        (int)(dist_mm / 10), (int)STRAIGHT_TARGET_DIST_CM);
    LCD_ShowString(0, 32, buf, BLACK, WHITE);

    switch (g_stop_reason) {
        case 0: snprintf(buf, 32, "STOP: DIST OK      "); break;
        case 1: snprintf(buf, 32, "STOP: TIMEOUT!     "); break;
        case 2: snprintf(buf, 32, "STOP: STALL!       "); break;
        default:snprintf(buf, 32, "STOP: ???          "); break;
    }
    LCD_ShowString(0, 144, buf,
        (g_stop_reason == 0) ? GREEN : RED, WHITE);

    /* 左右轮行程对比 — 诊断哪边动力强 */
    int32_t dist_l = Speed_GetLeftDistance(&g_speed_ctrl);
    int32_t dist_r = Speed_GetRightDistance(&g_speed_ctrl);
    snprintf(buf, 32, "L:%3dcm R:%3dcm       ",
        (int)(dist_l / 10), (int)(dist_r / 10));
    LCD_ShowString(0, 64, buf, BLACK, WHITE);
    if (dist_r > 0) {
        snprintf(buf, 32, "L/R=%.2f            ",
            (float)dist_l / (float)dist_r);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);
    }
}

const ModeInterface mode_straight = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M1:STRAIGHT",
};
