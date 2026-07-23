/**
 * @file    pid.h
 * @brief   增量式 PID 控制器头文件（用于电机速度闭环控制）
 *
 * 【PID 三参数通俗解释】
 *   - Kp (比例): "现在"的误差有多大 → 反应力度。大了振荡，小了响应慢
 *   - Ki (积分): "过去"积累了多少误差 → 消除稳态偏差。大了超调，小了有静差
 *   - Kd (微分): "将来"误差的变化趋势 → 抑制超调。大了噪声放大，小了没效果
 *
 * 【调参顺序（经典 Ziegler-Nichols 手调法）】
 *   1. 先只调 Kp：从小到大，直到小车开始小幅振荡 → 记下 Kp_crit
 *   2. 加入 Kd：抑制步骤1的振荡，让小车平稳定在目标附近
 *   3. 加入 Ki：消除残余的稳态误差（小车会慢慢逼近目标速度）
 *
 * 【增量式 vs 位置式 PID】
 *   本实现使用增量式：输出 = 上次输出 + Δu
 *   优点: 抗积分饱和、输出平滑、只需保存最近几次误差
 *
 * 【积分分离】
 *   当误差较大时（电机启动/急加速），暂停积分作用，防止积分饱和
 */

#ifndef __PID_H__
#define __PID_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  PID 参数结构体
 * ============================================================================
 */
typedef struct {
    float Kp;         /**< 比例系数 */
    float Ki;         /**< 积分系数 */
    float Kd;         /**< 微分系数 */

    /* 内部状态（调用者不需要手动修改） */
    float setpoint;   /**< 目标值 */
    float last_error; /**< 上一次误差 */
    float prev_error; /**< 上上次误差 */
    float integral;   /**< 积分累加值 */
    float output;     /**< 当前输出值 */

    /* 限幅参数 */
    float output_max; /**< 输出上限 */
    float output_min; /**< 输出下限 */
    float integral_max; /**< 积分上限（抗饱和） */

    /* 积分分离阈值 */
    float sep_threshold; /**< 误差超过此值时暂停积分 */

    /* 死区 */
    float deadband;   /**< 误差死区（|误差|<死区时输出不变） */
} PID_Controller_t;

/* ============================================================================
 *  函数声明
 * ============================================================================
 */

/**
 * @brief  PID 控制器初始化
 * @param  pid       控制器实例指针
 * @param  Kp, Ki, Kd  PID 三个系数
 * @param  out_min, out_max  输出限幅范围
 * @note   默认: integral_max = out_max * 0.5, deadband = 0, sep_threshold = out_max * 0.3
 */
void PID_Init(PID_Controller_t *pid, float Kp, float Ki, float Kd,
              float out_min, float out_max);

/**
 * @brief  PID 单次计算（核心函数）
 * @param  pid        控制器实例指针
 * @param  setpoint   目标值
 * @param  measured   当前测量值
 * @return PID 输出值（已在 [out_min, out_max] 范围内）
 * @note   必须在固定周期内调用（如每 10ms），否则 Ki/Kd 时间基准会乱
 */
float PID_Compute(PID_Controller_t *pid, float setpoint, float measured);

/**
 * @brief  重置 PID 控制器状态（切换目标或停止后重新启动时调用）
 * @param  pid  控制器实例指针
 */
void PID_Reset(PID_Controller_t *pid);

/**
 * @brief  动态修改 PID 参数（调试用）
 * @param  pid       控制器实例指针
 * @param  Kp, Ki, Kd 新的 PID 系数
 */
void PID_SetTunings(PID_Controller_t *pid, float Kp, float Ki, float Kd);

#ifdef __cplusplus
}
#endif

#endif /* __PID_H__ */
