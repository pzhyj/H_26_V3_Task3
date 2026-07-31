/**
 * @file    pid.c
 * @brief   通用位置式 PID 控制器实现 (Positional Form with Integral Separation)
 */

#include "pid.h"
#include <math.h>   /* fabsf */

/* ============================================================================
 *  内部工具函数
 * ============================================================================ */

/** 限幅函数 */
static float clamp(float val, float min_val, float max_val)
{
    if (val > max_val) return max_val;
    if (val < min_val) return min_val;
    return val;
}

/* ============================================================================
 *  API 实现
 * ============================================================================ */

/**
 * @brief  初始化 PID 控制器
 */
void PID_Init(PID_Controller *pid, const PID_Config *cfg)
{
    pid->cfg          = *cfg;
    pid->setpoint     = 0.0f;
    pid->current_value = 0.0f;
    pid->error        = 0.0f;
    pid->prev_error   = 0.0f;
    pid->integral     = 0.0f;
    pid->output       = 0.0f;
    pid->first_cycle  = 1;
}

/**
 * @brief  设置目标值
 */
void PID_SetSetpoint(PID_Controller *pid, float setpoint)
{
    pid->setpoint = setpoint;
}

/**
 * @brief  执行一次 PID 计算
 *
 * 位置式 PID (Positional Form):
 *   error = setpoint - current_value
 *
 *   if |error| < deadband → skip (return 0)
 *   if |error| > sep_threshold → Ki 置零 (积分分离)
 *
 *   P = Kp * error
 *   I = integral + Ki * error * dt  (然后钳位)
 *   D = Kd * (error - prev_error) / dt
 *
 *   output = P + I + D  (然后钳位到 output_min ~ output_max)
 */
float PID_Compute(PID_Controller *pid, float current_value, float dt)
{
    float P_term, I_term, D_term;
    float error;
    float effective_Ki;

    pid->current_value = current_value;
    error = pid->setpoint - current_value;
    pid->error = error;

    /* 死区检查 */
    if (fabsf(error) < pid->cfg.deadband) {
        /* 死区内输出归零, 但必须更新 prev_error!
         * 否则出死区时 D 项把多帧累积的变化当单帧处理, 产生巨大脉冲 */
        pid->prev_error = error;
        pid->integral   = 0.0f;
        pid->output     = 0.0f;
        return 0.0f;
    }

    /* 积分分离: 大偏差时禁用积分 */
    effective_Ki = (fabsf(error) > pid->cfg.sep_threshold) ? 0.0f : pid->cfg.Ki;

    /* P 项 */
    P_term = pid->cfg.Kp * error;

    /* I 项 (累积 + 限幅) */
    pid->integral += effective_Ki * error * dt;
    pid->integral = clamp(pid->integral,
        pid->cfg.integral_min, pid->cfg.integral_max);

    I_term = pid->integral;

    /* D 项 (首周期跳过) */
    if (pid->first_cycle || dt < 1e-6f) {
        D_term = 0.0f;
        pid->first_cycle = 0;
    } else {
        D_term = pid->cfg.Kd * (error - pid->prev_error) / dt;
    }

    pid->prev_error = error;

    /* 合并且限幅 */
    pid->output = P_term + I_term + D_term;
    pid->output = clamp(pid->output, pid->cfg.output_min, pid->cfg.output_max);

    return pid->output;
}

/**
 * @brief  重置 PID 状态
 */
void PID_Reset(PID_Controller *pid)
{
    pid->error       = 0.0f;
    pid->prev_error  = 0.0f;
    pid->integral    = 0.0f;
    pid->output      = 0.0f;
    pid->first_cycle = 1;
}

/**
 * @brief  在线修改 PID 参数
 */
void PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd)
{
    pid->cfg.Kp = Kp;
    pid->cfg.Ki = Ki;
    pid->cfg.Kd = Kd;
}

/**
 * @brief  获取当前偏差
 */
float PID_GetError(const PID_Controller *pid)
{
    return pid->error;
}

/**
 * @brief  获取当前输出
 */
float PID_GetOutput(const PID_Controller *pid)
{
    return pid->output;
}
