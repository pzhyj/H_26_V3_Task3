/**
 * @file    pid.h
 * @brief   通用增量式 PID 控制器
 *
 * 特性:
 *   - 增量式 (Incremental) PID 算法
 *   - 积分分离 (大偏差时禁用积分, 防止超调)
 *   - 输出限幅 + 积分限幅 (Anti-Windup)
 *   - 死区 (Deadband): 小偏差不调节
 *   - 在线参数调整
 */

#ifndef __PID_H
#define __PID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  PID 配置结构体
 * ============================================================================ */

typedef struct {
    float Kp;            /**< 比例增益 */
    float Ki;            /**< 积分增益 */
    float Kd;            /**< 微分增益 */
    float deadband;      /**< 死区范围 (偏差绝对值 < 此值不调节) */
    float output_max;    /**< 输出上限 */
    float output_min;    /**< 输出下限 */
    float integral_max;  /**< 积分上限 (Anti-Windup) */
    float integral_min;  /**< 积分下限 (Anti-Windup) */
    float sep_threshold; /**< 积分分离阈值 (偏差绝对值 > 此值, Ki=0) */
} PID_Config;

/* ============================================================================
 *  PID 状态结构体
 * ============================================================================ */

typedef struct {
    PID_Config cfg;          /**< PID 参数配置 */
    float setpoint;          /**< 目标值 */
    float current_value;     /**< 当前测量值 */
    float error;             /**< 本次偏差 */
    float prev_error;        /**< 上次偏差 (用于 D 项) */
    float integral;          /**< 积分累积值 */
    float output;            /**< PID 输出 */
    uint8_t first_cycle;     /**< 首周期标志 (跳过 D 项) */
} PID_Controller;

/* ============================================================================
 *  API 函数
 * ============================================================================ */

/**
 * @brief  初始化 PID 控制器
 * @param  pid  PID 控制器实例
 * @param  cfg  PID 参数配置
 */
void PID_Init(PID_Controller *pid, const PID_Config *cfg);

/**
 * @brief  设置目标值
 * @param  pid       PID 控制器实例
 * @param  setpoint  目标值
 */
void PID_SetSetpoint(PID_Controller *pid, float setpoint);

/**
 * @brief  执行一次 PID 计算
 * @param  pid            PID 控制器实例
 * @param  current_value  当前测量值
 * @param  dt             距上次计算的时间间隔 (秒)
 * @return PID 输出值
 *
 * 公式: output = Kp*e + Ki*∫e*dt + Kd*de/dt
 * 增量式: Δoutput = Kp*(e-e_prev) + Ki*e*dt + Kd*(e-2*e_prev+e_prev2)/dt
 *
 * 本项目使用位置式 PID (Positional), 带增量式优化:
 *   P_term = Kp * error
 *   I_term = Ki * integral (积分累加)
 *   D_term = Kd * (error - prev_error) / dt
 *   output = P_term + I_term + D_term
 */
float PID_Compute(PID_Controller *pid, float current_value, float dt);

/**
 * @brief  重置 PID 状态 (切换模式时使用)
 * @param  pid  PID 控制器实例
 */
void PID_Reset(PID_Controller *pid);

/**
 * @brief  在线修改 PID 参数
 * @param  pid  PID 控制器实例
 * @param  Kp   新的比例增益
 * @param  Ki   新的积分增益
 * @param  Kd   新的微分增益
 */
void PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd);

/**
 * @brief  获取当前偏差
 */
float PID_GetError(const PID_Controller *pid);

/**
 * @brief  获取当前输出
 */
float PID_GetOutput(const PID_Controller *pid);

#ifdef __cplusplus
}
#endif

#endif /* __PID_H */
