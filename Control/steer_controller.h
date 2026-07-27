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
 *  转向 PID 默认参数
 * ============================================================================ */

#define STEER_KP                  2.5f
#define STEER_KI                  0.1f
#define STEER_KD                  0.5f
#define STEER_DEADBAND            1.0f    /* 线位置偏差死区 */
#define STEER_OUTPUT_MAX          300.0f   /* 最大速度差 (mm/s) */
#define STEER_OUTPUT_MIN          -300.0f
#define STEER_INTEGRAL_MAX        150.0f
#define STEER_INTEGRAL_MIN        -150.0f
#define STEER_SEP_THRESHOLD       20.0f    /* 偏差>20禁用积分 (配合差比和差 ~±65范围) */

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
