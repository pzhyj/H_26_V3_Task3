/**
 * @file    steer_controller.h
 * @brief   转向控制器 — 基于灰度传感器线位置的 PID 转向修正
 *
 * 原理:
 *   灰度传感器检测黑线位置 → 计算偏差 (error)
 *   偏差通过 PID → 输出左右轮速度差 (differential)
 *   differential 叠加到基准速度上, 实现纠偏转向
 */

#ifndef __STEER_CONTROLLER_H
#define __STEER_CONTROLLER_H

#include <stdint.h>
#include "../LIB/pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  转向 PID 默认参数 (防振荡调优 — 循迹验证参数)
 *
 *  调参原则 (按顺序):
 *    ① 先调 Kp: 从小到大找临界振荡值, 取 60-70%
 *    ② 再调 Kd: 抑制 P 引起的摆动, Kd 要大 (2.0-3.5)
 *    ③ 最后 Ki: 极小值消除长直道稳态偏移
 *
 *  参考: Kp=1.2, Ki=0.005, Kd=3.0 为多届电赛循迹验证参数
 * ============================================================================ */

/** 比例增益 — 决定对线偏差的即时反应力度
 *  调大: 纠偏更快(可能摆动); 调小: 响应慢(可能跑偏)
 *  推荐范围: 0.8~2.0 */
#define STEER_KP                  2.0f

/** 积分增益 — 消除长直道稳态偏移, 值必须极小!
 *  调大: 低频振荡(积分饱和); 调小: 稳态有微小偏移
 *  推荐范围: 0.001~0.02 */
#define STEER_KI                  0.004f

/** 微分增益 — 抑制摆动的"阻尼器", 值要大!
 *  D 项预测线位置变化趋势, 提前减速纠偏, 消除超调振荡
 *  调大: 更强阻尼(但过大引入高频噪声); 调小: 摆动加剧
 *  推荐范围: 2.0~4.0 */
#define STEER_KD                  0.2f

/** 死区 — 线位置偏差小于此值不纠偏, 防止小幅抖动
 *  推荐范围: 1~4 */
#define STEER_DEADBAND            3.0f

/** 最大速度差 (mm/s) — 左右轮速度差上限
 *  推荐范围: 200~400 */
#define STEER_OUTPUT_MAX          350.0f
#define STEER_OUTPUT_MIN          -350.0f

/** 积分限幅 — 防止积分饱和导致低频振荡 */
#define STEER_INTEGRAL_MAX        60.0f
#define STEER_INTEGRAL_MIN        -60.0f

/** 积分分离阈值 — 偏差>此值时禁用积分 (弯道用纯 PD)
 *  推荐范围: 15~30 */
#define STEER_SEP_THRESHOLD       25.0f

/* ============================================================================
 *  转向控制器结构体
 * ============================================================================ */

typedef struct {
    PID_Controller pid;          /**< 转向 PID */
    float differential;          /**< 当前速度差 (mm/s), 正值=右偏→左轮加速 */
    int16_t line_position;       /**< 线位置偏差 (差比和差: ~-65~+65) */
    uint8_t line_detected;       /**< 是否检测到线 */
    uint8_t enabled;             /**< 是否使能 */
} SteerController;

/* ============================================================================
 *  API 函数
 * ============================================================================ */

/**
 * @brief  初始化转向控制器
 */
void Steer_Init(SteerController *st);

/**
 * @brief  执行转向 PID 计算
 * @param  st             转向控制器
 * @param  line_position  线位置偏差 (差比和差, ~-65~+65)
 * @param  line_detected  是否检测到线 (1=有, 0=无)
 * @param  dt             时间间隔 (s)
 * @return 速度差 (mm/s): 正值=左轮加速/右轮减速, 负值=右轮加速/左轮减速
 *
 * 转换关系:
 *   differential → 叠加到左右轮目标速度:
 *     target_left  = base_speed + differential/2
 *     target_right = base_speed - differential/2
 */
float Steer_Compute(SteerController *st,
    int16_t line_position, uint8_t line_detected, float dt);

/**
 * @brief  使能/禁用转向控制
 */
void Steer_SetEnabled(SteerController *st, uint8_t enabled);

/**
 * @brief  重置转向 PID 状态
 */
void Steer_Reset(SteerController *st);

/**
 * @brief  获取当前速度差
 */
float Steer_GetDifferential(const SteerController *st);

#ifdef __cplusplus
}
#endif

#endif /* __STEER_CONTROLLER_H */
