/**
 * @file    balance_controller.h
 * @brief   球平衡级联PID控制器 — Task3静态控球核心算法
 *
 * 【控制架构】
 *   外环(位置环): 球位置偏差(mm) → PID → 目标摆杆倾角(°)
 *   内环(倾角环): 摆杆倾角偏差(°) → PID → 步进电机速度(step/s)
 *
 * 【硬件依赖】
 *   - K230视觉模块: 球X位置 (mm), 沿摆杆方向
 *   - MPU6050陀螺仪: 摆杆倾角 Pitch (°)
 *   - MS42CG步进电机: 摆杆右端高度调节
 *
 * 【控制频率】
 *   100Hz (每10ms), 与主循环同步
 *
 * 【PID参数整定指南】
 *   1. 先调内环(倾角环): 将摆杆拨到某个角度, 看步进电机能否平滑归位
 *   2. 再调外环(位置环): 置球于O点, 看球是否能保持静止
 *   3. 联调: 运行Task3完整序列, 微调参数
 *
 * 【关键映射关系】
 *   步进步数 → 摆杆倾角:
 *     假设步进电机通过连杆推拉摆杆右端, 每步对应微小高度变化
 *     需实验标定: ANGLE_TO_STEPS = (步数变化) / (倾角变化°)
 *     暂用默认值, 实际使用时根据机械结构标定
 *
 *   倾角 → 球加速度:
 *     a_ball = g × sin(θ) ≈ g × θ (小角度近似)
 *     对于1°倾角: a ≈ 9.8 × (1/57.3) ≈ 0.17 m/s² = 170 mm/s²
 */

#ifndef __BALANCE_CONTROLLER_H
#define __BALANCE_CONTROLLER_H

#include "LIB/pid.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  控制器参数默认值 (可在线调整)
 * ============================================================================ */

/* ---- 位置环 (球位置 → 目标倾角) ---- */

/** 位置环Kp — 1mm位置偏差对应多少度倾角调整
 *  值越大, 球越快地滚回中心, 但可能震荡
 *  推荐范围: 0.02~0.20 (°/mm) */
#define BALANCE_POS_KP              0.08f

/** 位置环Ki — 持续偏差的积分补偿
 *  用于消除静差 (如摆杆不完全水平)
 *  推荐范围: 0.001~0.01 */
#define BALANCE_POS_KI              0.005f

/** 位置环Kd — 球速度的阻尼
 *  防止球滚过头 (超调), 值越大"刹车"越猛
 *  推荐范围: 0.01~0.10 */
#define BALANCE_POS_KD              0.04f

/** 位置环死区 (mm) — 小偏差不调节, 防抖 */
#define BALANCE_POS_DEADBAND        1.0f

/** 位置环输出限幅 (°) — 最大允许倾角 */
#define BALANCE_POS_OUTPUT_MAX      8.0f
#define BALANCE_POS_OUTPUT_MIN     -8.0f

/** 位置环积分限幅 */
#define BALANCE_POS_INTEGRAL_MAX    3.0f
#define BALANCE_POS_INTEGRAL_MIN   -3.0f

/** 位置环积分分离阈值 (°) — 大偏差时禁用积分 */
#define BALANCE_POS_SEP_THRESHOLD   30.0f

/* ---- 倾角环 (摆杆倾角 → 步进速度) ---- */

/** 倾角环Kp — 1°倾角偏差对应多少步/s速度
 *  值越大, 电机反应越猛, 但可能抖动
 *  推荐范围: 100~1000 (step/s/°) */
#define BALANCE_ANGLE_KP            400.0f

/** 倾角环Ki — 持续角度偏差的积分 (消除机械回差)
 *  推荐范围: 10~100 */
#define BALANCE_ANGLE_KI            40.0f

/** 倾角环Kd — 角速度阻尼 (预测过冲)
 *  推荐范围: 50~500 */
#define BALANCE_ANGLE_KD            150.0f

/** 倾角环死区 (°) */
#define BALANCE_ANGLE_DEADBAND      0.05f

/** 倾角环输出限幅 (step/s) */
#define BALANCE_ANGLE_OUTPUT_MAX    40000.0f
#define BALANCE_ANGLE_OUTPUT_MIN   -40000.0f

/** 倾角环积分限幅 */
#define BALANCE_ANGLE_INTEGRAL_MAX  10000.0f
#define BALANCE_ANGLE_INTEGRAL_MIN -10000.0f

/** 倾角环积分分离阈值 (°) */
#define BALANCE_ANGLE_SEP_THRESHOLD 5.0f

/* ---- 物理参数 ---- */

/** 步进电机步数→角度映射 (step/°) — 需实验标定!
 *  16细分 + 丝杆导程/连杆传动比决定此值
 *  例如: 3200步/圈 ÷ 360° × 连杆传动比 */
#define BALANCE_STEPS_PER_DEGREE    200.0f

/** 目标位置容差 (mm) — ±此范围内认为"到达" */
#define BALANCE_TARGET_TOLERANCE_MM 10.0f

/* ============================================================================
 *  控制器状态结构体
 * ============================================================================ */

typedef struct {
    /* 双PID控制器 */
    PID_Controller pos_pid;   /**< 位置环: 球位置→目标倾角 */
    PID_Controller angle_pid; /**< 倾角环: 倾角→步进速度 */

    /* 当前传感器数据 */
    float ball_pos_mm;        /**< 球X位置 (mm, K230检测) */
    float pitch_deg;          /**< 摆杆倾角 (°, MPU6050检测) */
    float ball_detected;      /**< 球是否被检测到 (1=是, 0=否) */

    /* 控制输出 */
    float target_angle_deg;   /**< 位置环输出: 目标倾角 (°) */
    float target_speed;       /**< 倾角环输出: 步进电机速度 (step/s) */

    /* 目标位置 (Task3序列使用) */
    float target_pos_mm;      /**< 目标球位置 (mm) */
    uint8_t target_reached;   /**< 目标是否已到达 */

    /* 运行状态 */
    uint8_t enabled;          /**< 控制器使能 */
    uint8_t ball_lost_cnt;    /**< 球丢失计数器 */
    uint32_t settle_start_ms; /**< 开始稳定的时间 */
    uint8_t settled;          /**< 是否已稳定 */
} BalanceController;

/* ============================================================================
 *  API 函数声明
 * ============================================================================ */

/**
 * @brief  初始化球平衡控制器
 * @param  bc  控制器实例指针
 * @note   初始化双PID (位置环+倾角环)为默认参数
 */
void Balance_Init(BalanceController *bc);

/**
 * @brief  设置球目标位置 (mm)
 * @param  bc      控制器实例
 * @param  pos_mm  目标位置 (mm, 相对于O点, 正=右)
 */
void Balance_SetTarget(BalanceController *bc, float pos_mm);

/**
 * @brief  执行一次控制计算 (每10ms调用)
 * @param  bc          控制器实例
 * @param  ball_pos_mm 当前球X位置 (mm)
 * @param  pitch_deg   当前摆杆倾角 (°, MPU6050)
 * @param  ball_valid  球是否被检测到 (1=是)
 * @param  dt_s        距上次计算的时间间隔 (秒, 通常0.01)
 * @return 步进电机目标速度 (step/s, 正=CW, 负=CCW)
 *
 * @note   调用者将返回值传给 Stepper_SetSpeed()
 *         如果球丢失超过20个周期(200ms), 输出归零 (安全保护)
 */
int32_t Balance_Compute(BalanceController *bc,
                         float ball_pos_mm, float pitch_deg,
                         uint8_t ball_valid, float dt_s);

/**
 * @brief  启用/禁用控制器
 * @param  bc      控制器实例
 * @param  enable  1=启用, 0=禁用
 * @note   禁用时清零所有PID状态
 */
void Balance_Enable(BalanceController *bc, uint8_t enable);

/**
 * @brief  在线调整位置环PID参数
 */
void Balance_SetPosPID(BalanceController *bc, float Kp, float Ki, float Kd);

/**
 * @brief  在线调整倾角环PID参数
 */
void Balance_SetAnglePID(BalanceController *bc, float Kp, float Ki, float Kd);

/**
 * @brief  获取目标是否已到达
 * @return 1=球在目标位置容差范围内, 0=未到达
 */
uint8_t Balance_IsTargetReached(const BalanceController *bc);

/**
 * @brief  重置控制器 (切换目标时调用)
 */
void Balance_Reset(BalanceController *bc);

#ifdef __cplusplus
}
#endif

#endif /* __BALANCE_CONTROLLER_H */
