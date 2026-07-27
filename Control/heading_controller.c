/**
 * @file    heading_controller.c
 * @brief   航向控制器实现 — 陀螺仪偏航角 PID
 */

#include "heading_controller.h"
#include <math.h>

/* ---- 角度归一化: 限制到 [-180, 180] 范围 ---- */
static float NormalizeAngle(float angle)
{
    while (angle > 180.0f)  angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

/* ---- 角度偏差计算: 考虑 360° 环绕 ---- */
static float AngleError(float current, float reference)
{
    float error = NormalizeAngle(current - reference);
    return error;
}

/* ============================================================================
 *  API 实现
 * ============================================================================ */

void Heading_Init(HeadingController *hc)
{
    PID_Config cfg = {
        .Kp             = HEADING_KP,
        .Ki             = HEADING_KI,
        .Kd             = HEADING_KD,
        .deadband       = HEADING_DEADBAND,
        .output_max     = HEADING_OUTPUT_MAX,
        .output_min     = HEADING_OUTPUT_MIN,
        .integral_max   = HEADING_INTEGRAL_MAX,
        .integral_min   = HEADING_INTEGRAL_MIN,
        .sep_threshold  = HEADING_SEP_THRESHOLD,
    };
    PID_Init(&hc->pid, &cfg);
    PID_SetSetpoint(&hc->pid, 0.0f);

    hc->reference_yaw = 0.0f;
    hc->current_yaw   = 0.0f;
    hc->differential  = 0.0f;
    hc->enabled       = 0;
}

void Heading_Lock(HeadingController *hc, float current_yaw)
{
    hc->reference_yaw = NormalizeAngle(current_yaw);
    hc->current_yaw   = hc->reference_yaw;
    PID_SetSetpoint(&hc->pid, 0.0f);  /* 目标偏差=0 */
}

void Heading_SetTarget(HeadingController *hc, float target_yaw)
{
    hc->reference_yaw = NormalizeAngle(target_yaw);
    PID_SetSetpoint(&hc->pid, 0.0f);
}

void Heading_TurnBy(HeadingController *hc, float delta_deg)
{
    /* 基于当前参考航向计算新目标 (而非当前 yaw, 避免累积误差) */
    float target = NormalizeAngle(hc->reference_yaw + delta_deg);
    Heading_SetTarget(hc, target);
}

float Heading_Compute(HeadingController *hc, float current_yaw, float dt)
{
    hc->current_yaw = NormalizeAngle(current_yaw);

    if (!hc->enabled) {
        hc->differential = 0.0f;
        return 0.0f;
    }

    /* 计算角度偏差 (带环绕处理) */
    float error = AngleError(hc->current_yaw, hc->reference_yaw);

    /* PID 计算 (setpoint=0, current=error) */
    hc->differential = PID_Compute(&hc->pid, error, dt);

    return hc->differential;
}

void Heading_SetEnabled(HeadingController *hc, uint8_t enabled)
{
    hc->enabled = enabled;
    if (!enabled) {
        hc->differential = 0.0f;
        PID_Reset(&hc->pid);
    }
}

void Heading_Reset(HeadingController *hc)
{
    PID_Reset(&hc->pid);
    hc->differential  = 0.0f;
    hc->reference_yaw = 0.0f;
    hc->current_yaw   = 0.0f;
}

float Heading_GetDifferential(const HeadingController *hc)
{
    return hc->differential;
}

float Heading_GetError(const HeadingController *hc)
{
    return AngleError(hc->current_yaw, hc->reference_yaw);
}
