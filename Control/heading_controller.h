/**
 * @file    heading_controller.h
 * @brief   航向控制器 — 基于 MPU6050 陀螺仪偏航角的 PID 航向锁定
 *
 * 原理:
 *   记录初始偏航角 (Yaw) → 检测当前偏航角偏差
 *   偏差通过 PID → 输出左右轮速度差修正
 *   主要用于直线行驶的航向保持
 */

#ifndef __HEADING_CONTROLLER_H
#define __HEADING_CONTROLLER_H

#include <stdint.h>
#include "../LIB/pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  航向 PID 默认参数
 * ============================================================================ */

#define HEADING_KP                6.0f
#define HEADING_KI                0.05f
#define HEADING_KD                0.3f
#define HEADING_DEADBAND          0.5f    /* 度 */
#define HEADING_OUTPUT_MAX        200.0f   /* 最大速度差 (mm/s) */
#define HEADING_OUTPUT_MIN        -200.0f
#define HEADING_INTEGRAL_MAX      100.0f
#define HEADING_INTEGRAL_MIN      -100.0f
#define HEADING_SEP_THRESHOLD     15.0f    /* 度, 偏差大时禁用积分 */

/* ============================================================================
 *  航向控制器结构体
 * ============================================================================ */

typedef struct {
    PID_Controller pid;          /**< 航向 PID */
    float reference_yaw;         /**< 参考偏航角 (初始方向) */
    float current_yaw;           /**< 当前偏航角 */
    float differential;          /**< 速度差输出 (mm/s) */
    uint8_t enabled;             /**< 是否使能 */
} HeadingController;

/* ============================================================================
 *  API 函数
 * ============================================================================ */

/**
 * @brief  初始化航向控制器
 */
void Heading_Init(HeadingController *hc);

/**
 * @brief  锁定当前航向 (记录当前 Yaw 为参考方向)
 * @param  hc          航向控制器
 * @param  current_yaw 当前偏航角 (度)
 */
void Heading_Lock(HeadingController *hc, float current_yaw);

/**
 * @brief  设置目标航向角 (绝对)
 * @param  hc       航向控制器
 * @param  target_yaw  目标偏航角 (度)
 */
void Heading_SetTarget(HeadingController *hc, float target_yaw);

/**
 * @brief  设置相对转角 (原地 pivot)
 * @param  hc        航向控制器
 * @param  delta_deg 相对转角 (度, 正值=左转/逆时针, 负值=右转/顺时针)
 * @note   内部计算 target = NormalizeAngle(current_yaw + delta_deg)
 *         调用前应先 Heading_Lock() 设定参考方向
 */
void Heading_TurnBy(HeadingController *hc, float delta_deg);

/**
 * @brief  执行航向 PID 计算
 * @param  hc          航向控制器
 * @param  current_yaw 当前偏航角 (度)
 * @param  dt          时间间隔 (s)
 * @return 速度差 (mm/s): 正值=需要左转, 负值=需要右转
 */
float Heading_Compute(HeadingController *hc, float current_yaw, float dt);

/**
 * @brief  使能/禁用航向控制
 */
void Heading_SetEnabled(HeadingController *hc, uint8_t enabled);

/**
 * @brief  重置航向 PID 状态
 */
void Heading_Reset(HeadingController *hc);

/**
 * @brief  获取当前速度差
 */
float Heading_GetDifferential(const HeadingController *hc);

/**
 * @brief  获取偏航角误差
 */
float Heading_GetError(const HeadingController *hc);

#ifdef __cplusplus
}
#endif

#endif /* __HEADING_CONTROLLER_H */
