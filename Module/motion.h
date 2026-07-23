/**
 * @file    motion.h
 * @brief   小车运动控制模块头文件
 *
 * 【运动学模型 — 双轮差速底盘】
 *
 *   车体坐标:       前进方向 →
 *              ┌──────────────────┐
 *              │                  │
 *        左轮  │    重心(center)  │  右轮
 *        MotorA│                  │ MotorB
 *              └──────────────────┘
 *              |←— 轮距 240mm —→|
 *
 *   - 直线行驶: V_left = V_right (同速同向)
 *   - 原地转弯: V_left = -V_right (同速反向)
 *   - 圆弧行驶: |V_left| ≠ |V_right| (差速, 同向)
 *
 * 【运动指令结构】
 *   每个运动原语通过 Motion_StartXxx() 设置目标参数，
 *   然后主循环中周期性调用 Motion_Update() 执行。
 *   运动完成后 Motion_IsDone() 返回 true。
 *
 * 【PID 控制回路频率】
 *   推荐 100Hz (每 10ms 调用一次 Motion_Update)
 */

#ifndef __MOTION_H__
#define __MOTION_H__

#include <stdint.h>
#include <stdbool.h>
#include "pid.h"
#include "motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  运动类型枚举
 * ============================================================================
 */
typedef enum {
    MOTION_IDLE = 0,        /**< 空闲 */
    MOTION_STRAIGHT,        /**< 直线行驶（指定距离） */
    MOTION_TURN_90,         /**< 直角转弯（原地 90°） */
    MOTION_ARC,             /**< 圆弧行驶（差速转向） */
    MOTION_CONST_SPEED,     /**< 匀速行驶（指定时长） */
    MOTION_VAR_SPEED,       /**< 变加速/变减速行驶 */
    MOTION_U_TURN,          /**< 原地掉头（180°） */
    MOTION_STOP,            /**< 紧急停止 */
} Motion_Type_t;

/* ============================================================================
 *  运动方向枚举
 * ============================================================================
 */
typedef enum {
    DIR_FORWARD = 0,        /**< 前进 */
    DIR_BACKWARD,           /**< 后退 */
    DIR_LEFT,               /**< 左转 */
    DIR_RIGHT,              /**< 右转 */
} Motion_Dir_t;

/* ============================================================================
 *  运动子阶段枚举
 * ============================================================================
 */
typedef enum {
    PHASE_ACCEL = 0,        /**< 加速阶段 */
    PHASE_CRUISE,           /**< 匀速阶段 */
    PHASE_DECEL,            /**< 减速阶段 */
    PHASE_DONE,             /**< 完成 */
} Motion_Phase_t;

/* ============================================================================
 *  运动控制数据结构
 * ============================================================================
 */
typedef struct {
    /* 当前运动配置 */
    Motion_Type_t  type;          /**< 运动类型 */
    Motion_Phase_t phase;         /**< 当前子阶段 */
    bool           is_done;       /**< 运动是否完成 */

    /* 目标参数 */
    int32_t  target_pulses_a;     /**< 左轮目标脉冲数 */
    int32_t  target_pulses_b;     /**< 右轮目标脉冲数 */
    uint32_t target_speed_a;      /**< 左轮目标速度 (PWM 0~999) */
    uint32_t target_speed_b;      /**< 右轮目标速度 (PWM 0~999) */
    uint32_t cruise_time_ms;      /**< 匀速阶段持续时间 */
    uint32_t ramp_time_ms;        /**< 加减速时间 */

    /* 起点记录（用于计算已走距离） */
    int32_t  start_pulses_a;
    int32_t  start_pulses_b;

    /* 阶段计时 */
    uint32_t phase_start_ms;      /**< 当前阶段的起始时间戳 */
    uint32_t elapsed_ms;          /**< 从运动开始累计的时间 */

    /* 变加速参数 */
    uint32_t speed_start;         /**< 起始速度 */
    uint32_t speed_end;           /**< 终止速度 */

    /* PID 控制器（左右轮各一个） */
    PID_Controller_t pid_left;
    PID_Controller_t pid_right;
} Motion_Ctrl_t;

/* ============================================================================
 *  全局运动控制器（外部可见，供 main 使用）
 * ============================================================================
 */
extern Motion_Ctrl_t g_motion;

/* ============================================================================
 *  函数声明
 * ============================================================================
 */

/**
 * @brief  运动模块初始化
 * @note   初始化双路 PID 控制器，设置默认 PID 参数
 */
void Motion_Init(void);

/**
 * @brief  运动状态机更新（主循环中以 100Hz 调用）
 * @param  dt_ms  距离上次调用的时间 (ms)，通常为 10
 * @note   此函数读取编码器数据、计算 PID、设置 PWM
 */
void Motion_Update(uint32_t dt_ms);

/**
 * @brief  查询当前运动是否完成
 * @return true=已完成, false=执行中
 */
bool Motion_IsDone(void);

/**
 * @brief  紧急停止（立即刹车，清除所有运动状态）
 */
void Motion_EmergencyStop(void);

/* ============================================================================
 *  运动原语 — 设置函数（调用后由 Motion_Update 自动执行）
 * ============================================================================
 */

/**
 * @brief  直线行驶（指定距离，带匀加速→匀速→匀减速）
 * @param  distance_mm  行驶距离 (mm)，正=前进，负=后退
 * @param  speed        巡航速度 (PWM 0~999)
 * @param  ramp_ms      加减速时间 (ms)，0=使用默认值 200ms
 *
 * 原理: 编码器累计脉冲作为距离反馈，到达目标后自动减速停止。
 *       PID 闭环保证左右轮速度一致（直线不跑偏）。
 */
void Motion_StartStraight(float distance_mm, uint32_t speed, uint32_t ramp_ms);

/**
 * @brief  直角转弯（原地 90°，带缓起缓停）
 * @param  dir    DIR_LEFT 或 DIR_RIGHT
 * @param  speed  转向速度 (PWM 0~999)，默认 500
 *
 * 原理: 两轮反向等速旋转 → 车体以轮距中心为轴旋转
 *       90° 弧长 = π × (轮距/2) × 90/360
 *       编码器脉冲数作为转角反馈
 */
void Motion_StartTurn90(Motion_Dir_t dir, uint32_t speed);

/**
 * @brief  圆弧行驶（差速转弯，车体沿弧线前进）
 * @param  radius_mm  转弯半径 (mm)，正=左转，负=右转
 * @param  angle_deg  圆弧角度 (度)
 * @param  speed      外轮速度 (PWM 0~999)
 *
 * 原理: 内轮速度 = 外轮速度 × (R - 轮距/2) / (R + 轮距/2)
 *       两轮都在前进方向，但速度不同 → 走弧线
 */
void Motion_StartArc(float radius_mm, float angle_deg, uint32_t speed);

/**
 * @brief  匀速行驶（定速巡航指定时间，PID 闭环稳速）
 * @param  speed_a  左轮速度 (PWM 0~999)
 * @param  speed_b  右轮速度 (PWM 0~999)
 * @param  time_ms  持续时间 (ms)
 */
void Motion_StartConstSpeed(uint32_t speed_a, uint32_t speed_b, uint32_t time_ms);

/**
 * @brief  变加速/变减速直线行驶（S曲线或梯形速度曲线）
 * @param  distance_mm    行驶距离 (mm)
 * @param  speed_start    起始速度 (PWM 0~999)，如 100
 * @param  speed_peak     峰值速度 (PWM 0~999)，如 800
 * @param  speed_end      结束速度 (PWM 0~999)，如 200
 * @param  accel_time_ms  加速阶段时长 (ms)
 * @param  decel_time_ms  减速阶段时长 (ms)
 *
 * 原理: 速度从 start→peak（加速）→ peak 巡航 → peak→end（减速）
 *       全程用编码器反馈做位置累加，到达目标距离后停止。
 */
void Motion_StartVarSpeed(float distance_mm,
                          uint32_t speed_start, uint32_t speed_peak, uint32_t speed_end,
                          uint32_t accel_time_ms, uint32_t decel_time_ms);

/**
 * @brief  原地掉头（180° 原地旋转）
 * @param  dir    DIR_LEFT 或 DIR_RIGHT
 * @param  speed  转向速度 (PWM 0~999)
 *
 * 原理: 同直角转弯，但目标角度是 180°
 */
void Motion_StartUTurn(Motion_Dir_t dir, uint32_t speed);

#ifdef __cplusplus
}
#endif

#endif /* __MOTION_H__ */
