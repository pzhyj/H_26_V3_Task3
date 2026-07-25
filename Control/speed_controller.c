/**
 * @file    speed_controller.c
 * @brief   速度控制器实现 — 双轮独立速度 PID
 */

#include "speed_controller.h"
#include <math.h>

/* ============================================================================
 *  内部函数
 * ============================================================================ */

/** 限幅 */
static int16_t clamp_i16(int16_t val, int16_t min_val, int16_t max_val)
{
    if (val > max_val) return max_val;
    if (val < min_val) return min_val;
    return val;
}

/* ---- 单轮速度 PID 配置初始化 ---- */
static void _InitOneSpeed(SpeedController *sc, int16_t base_pwm)
{
    PID_Config cfg = {
        .Kp             = SPEED_KP,
        .Ki             = SPEED_KI,
        .Kd             = SPEED_KD,
        .deadband       = SPEED_DEADBAND,
        .output_max     = SPEED_OUTPUT_MAX,
        .output_min     = SPEED_OUTPUT_MIN,
        .integral_max   = SPEED_INTEGRAL_MAX,
        .integral_min   = SPEED_INTEGRAL_MIN,
        .sep_threshold  = SPEED_SEP_THRESHOLD,
    };
    PID_Init(&sc->pid, &cfg);
    PID_SetSetpoint(&sc->pid, 0.0f);

    sc->pulse_count      = 0;
    sc->last_pulse_count = 0;
    sc->direction        = 1;
    sc->raw_speed_cm_s   = 0.0f;
    sc->filtered_speed   = 0.0f;
    sc->total_distance_mm = 0;
    sc->base_pwm         = base_pwm;
    sc->pid_correction   = 0;
    sc->current_pwm      = 0;
    sc->enabled          = 0;
}

/* ---- 单轮速度计算 (脉冲差分法) ---- */
static void _UpdateOneSpeed(SpeedController *sc, int32_t pulses, int16_t dir)
{
    sc->direction = dir;

    /* 累计脉冲 */
    sc->pulse_count += pulses;

    /* 累加距离 (浮点累加, 避免整数截断) */
    sc->total_distance_mm += (float)pulses * ENCODER_MM_PER_PULSE;
}

/* ---- 单轮 PID 控制更新 ---- */
static int16_t _ControlOneSpeed(SpeedController *sc, float dt)
{
    int16_t new_pwm;

    if (!sc->enabled) {
        /* 未使能: 只更新速度测量, 不输出 */
        sc->raw_speed_cm_s = 0.0f;
        sc->filtered_speed = 0.0f;
        sc->current_pwm    = 0;
        return 0;
    }

    /* 计算原始速度 */
    int32_t delta_pulses = sc->pulse_count - sc->last_pulse_count;
    sc->last_pulse_count = sc->pulse_count;

    sc->raw_speed_cm_s = (float)delta_pulses * ENCODER_MM_PER_PULSE
                         / 10.0f / dt;  /* mm → cm */

    /* EMA 滤波 */
    sc->filtered_speed = SPEED_EMA_ALPHA * sc->raw_speed_cm_s
                       + (1.0f - SPEED_EMA_ALPHA) * sc->filtered_speed;

    /* 速度 PID 计算 */
    float correction = PID_Compute(&sc->pid, sc->filtered_speed, dt);

    /* 取整 + 斜率限制 */
    int16_t target_correction = (int16_t)correction;
    int16_t slew = clamp_i16(target_correction - sc->pid_correction,
                   -SPEED_PWM_SLEW_LIMIT, SPEED_PWM_SLEW_LIMIT);
    sc->pid_correction += slew;

    /* 叠加到 BASE_PWM */
    new_pwm = sc->base_pwm + sc->pid_correction;
    new_pwm = clamp_i16(new_pwm, 0, 999);

    sc->current_pwm = new_pwm;
    return new_pwm;
}

/* ============================================================================
 *  API 实现
 * ============================================================================ */

void Speed_Init(DualSpeedController *sc, int16_t base_pwm)
{
    _InitOneSpeed(&sc->left, base_pwm);
    _InitOneSpeed(&sc->right, base_pwm);

    sc->target_speed_cm_s = 0.0f;
    sc->left_target       = 0.0f;
    sc->right_target      = 0.0f;
    sc->base_pwm          = base_pwm;
    sc->mode              = 0;
}

void Speed_SetTarget(DualSpeedController *sc, float speed_cm_s)
{
    sc->target_speed_cm_s = speed_cm_s;
    sc->left_target       = speed_cm_s;
    sc->right_target      = speed_cm_s;
    sc->mode              = 0;  /* 直行模式 */

    PID_SetSetpoint(&sc->left.pid, speed_cm_s);
    PID_SetSetpoint(&sc->right.pid, speed_cm_s);

    sc->left.enabled  = (speed_cm_s != 0.0f) ? 1 : 0;
    sc->right.enabled = (speed_cm_s != 0.0f) ? 1 : 0;
}

void Speed_SetDifferential(DualSpeedController *sc,
    float left_cm_s, float right_cm_s)
{
    sc->left_target  = left_cm_s;
    sc->right_target = right_cm_s;
    sc->mode         = 1;  /* 差速模式 */

    PID_SetSetpoint(&sc->left.pid, left_cm_s);
    PID_SetSetpoint(&sc->right.pid, right_cm_s);

    sc->left.enabled  = 1;
    sc->right.enabled = 1;
}

void Speed_UpdateEncoders(DualSpeedController *sc,
    int32_t left_pulses, int32_t right_pulses,
    int16_t left_dir, int16_t right_dir)
{
    _UpdateOneSpeed(&sc->left, left_pulses, left_dir);
    _UpdateOneSpeed(&sc->right, right_pulses, right_dir);
}

void Speed_ControlUpdate(DualSpeedController *sc, float dt,
    int16_t *pwm_a, int16_t *pwm_b)
{
    *pwm_a = _ControlOneSpeed(&sc->left, dt);
    *pwm_b = _ControlOneSpeed(&sc->right, dt);
}

void Speed_Stop(DualSpeedController *sc)
{
    sc->left.enabled  = 0;
    sc->right.enabled = 0;
    sc->left.current_pwm  = 0;
    sc->right.current_pwm = 0;
    sc->left.pid_correction = 0;
    sc->right.pid_correction = 0;

    PID_Reset(&sc->left.pid);
    PID_Reset(&sc->right.pid);
}

void Speed_SetEnabled(DualSpeedController *sc, uint8_t enabled)
{
    sc->left.enabled  = enabled;
    sc->right.enabled = enabled;
}

void Speed_ResetDistance(DualSpeedController *sc)
{
    sc->left.total_distance_mm  = 0;
    sc->right.total_distance_mm = 0;
}

int32_t Speed_GetLeftDistance(const DualSpeedController *sc)
{
    return (int32_t)sc->left.total_distance_mm;
}

int32_t Speed_GetRightDistance(const DualSpeedController *sc)
{
    return (int32_t)sc->right.total_distance_mm;
}

int32_t Speed_GetAverageDistance(const DualSpeedController *sc)
{
    return (int32_t)((sc->left.total_distance_mm + sc->right.total_distance_mm) * 0.5f);
}

int16_t Speed_GetLeftSpeed_x10(const DualSpeedController *sc)
{
    return (int16_t)(sc->left.filtered_speed * 10.0f);
}

int16_t Speed_GetRightSpeed_x10(const DualSpeedController *sc)
{
    return (int16_t)(sc->right.filtered_speed * 10.0f);
}
