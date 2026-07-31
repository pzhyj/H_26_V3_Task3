/**
 * @file    steer_controller.c
 * @brief   转向控制器实现 — 灰度线位置 PID
 */

#include "steer_controller.h"

/* ============================================================================
 *  API 实现
 * ============================================================================ */

void Steer_Init(SteerController *st)
{
    PID_Config cfg = {
        .Kp             = STEER_KP,
        .Ki             = STEER_KI,
        .Kd             = STEER_KD,
        .deadband       = STEER_DEADBAND,
        .output_max     = STEER_OUTPUT_MAX,
        .output_min     = STEER_OUTPUT_MIN,
        .integral_max   = STEER_INTEGRAL_MAX,
        .integral_min   = STEER_INTEGRAL_MIN,
        .sep_threshold  = STEER_SEP_THRESHOLD,
    };
    PID_Init(&st->pid, &cfg);
    PID_SetSetpoint(&st->pid, 0.0f);  /* 目标: 线在正中 (偏差=0) */

    st->differential   = 0.0f;
    st->line_position  = 0;
    st->line_detected  = 0;
    st->enabled        = 0;
}

float Steer_Compute(SteerController *st,
    int16_t line_position, uint8_t line_detected, float dt)
{
    st->line_position = line_position;
    st->line_detected = line_detected;

    if (!st->enabled) {
        st->differential = 0.0f;
        return 0.0f;
    }

    /* 如果线丢失: 保持上次输出 (不累积积分) */
    if (!line_detected) {
        /* 保持当前输出, 重置积分防止 windup */
        st->pid.integral = 0.0f;
        return st->differential;
    }

    /* 线位置 PID 计算
     * setpoint = 0 (目标线在正中)
     * 取反: position>0(线偏右) → error>0 → 输出>0 → 左轮加速 → 车右转回线
     */
    st->differential = PID_Compute(&st->pid, -(float)line_position, dt);

    return st->differential;
}

void Steer_SetEnabled(SteerController *st, uint8_t enabled)
{
    st->enabled = enabled;
    if (!enabled) {
        st->differential = 0.0f;
        PID_Reset(&st->pid);
    }
}

void Steer_Reset(SteerController *st)
{
    PID_Reset(&st->pid);
    st->differential  = 0.0f;
    st->line_position = 0;
    st->line_detected = 0;
}

float Steer_GetDifferential(const SteerController *st)
{
    return st->differential;
}
