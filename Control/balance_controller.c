/**
 * @file    balance_controller.c
 * @brief   球平衡级联PID控制器实现
 *
 * 【控制原理】
 *
 *   球在摆杆上的动力学:
 *     m·a = m·g·sin(θ) ≈ m·g·θ   (θ小角度)
 *     其中: a = 球的加速度沿摆杆方向
 *           θ = 摆杆倾角
 *           g = 重力加速度
 *
 *   级联控制:
 *     外环(位置环): e_pos = target_pos - ball_pos
 *                   θ_target = PID_pos(e_pos)
 *                   限幅: ±8° (机械限制)
 *
 *     内环(倾角环): e_angle = θ_target - pitch
 *                   speed = PID_angle(e_angle)
 *                   限幅: ±40000 step/s
 *
 *   安全保护:
 *     - 球丢失 > 200ms → 输出归零 (电机停止)
 *     - 倾角超过限幅 → 钳位 + 积分清零 (Anti-Windup)
 *     - 目标位置到达检测: |误差| < 容差 持续10周期
 */

#include "balance_controller.h"
#include <math.h>   /* fabsf */

/* ============================================================================
 *  内部常量
 * ============================================================================ */

/** 球丢失最大容忍周期数 (10ms/周期) — 超过后停止控制 */
#define BALL_LOST_MAX_CYCLES        20

/** 目标到达稳定周期数 — 连续N个周期误差在容差内才判定"到达" */
#define TARGET_SETTLE_CYCLES        10

/* ============================================================================
 *  API 实现
 * ============================================================================ */

/**
 * @brief  初始化球平衡控制器
 */
void Balance_Init(BalanceController *bc)
{
    PID_Config pos_cfg, angle_cfg;

    /* ---- 位置环PID配置 ---- */
    pos_cfg.Kp            = BALANCE_POS_KP;
    pos_cfg.Ki            = BALANCE_POS_KI;
    pos_cfg.Kd            = BALANCE_POS_KD;
    pos_cfg.deadband      = BALANCE_POS_DEADBAND;
    pos_cfg.output_max    = BALANCE_POS_OUTPUT_MAX;
    pos_cfg.output_min    = BALANCE_POS_OUTPUT_MIN;
    pos_cfg.integral_max  = BALANCE_POS_INTEGRAL_MAX;
    pos_cfg.integral_min  = BALANCE_POS_INTEGRAL_MIN;
    pos_cfg.sep_threshold = BALANCE_POS_SEP_THRESHOLD;
    PID_Init(&bc->pos_pid, &pos_cfg);
    PID_SetSetpoint(&bc->pos_pid, 0.0f);  /* 默认目标: O点 */

    /* ---- 倾角环PID配置 ---- */
    angle_cfg.Kp            = BALANCE_ANGLE_KP;
    angle_cfg.Ki            = BALANCE_ANGLE_KI;
    angle_cfg.Kd            = BALANCE_ANGLE_KD;
    angle_cfg.deadband      = BALANCE_ANGLE_DEADBAND;
    angle_cfg.output_max    = BALANCE_ANGLE_OUTPUT_MAX;
    angle_cfg.output_min    = BALANCE_ANGLE_OUTPUT_MIN;
    angle_cfg.integral_max  = BALANCE_ANGLE_INTEGRAL_MAX;
    angle_cfg.integral_min  = BALANCE_ANGLE_INTEGRAL_MIN;
    angle_cfg.sep_threshold = BALANCE_ANGLE_SEP_THRESHOLD;
    PID_Init(&bc->angle_pid, &angle_cfg);
    PID_SetSetpoint(&bc->angle_pid, 0.0f);  /* 默认目标: 水平 */

    /* ---- 状态初始化 ---- */
    bc->ball_pos_mm      = 0.0f;
    bc->pitch_deg        = 0.0f;
    bc->ball_detected    = 0.0f;
    bc->target_angle_deg = 0.0f;
    bc->target_speed     = 0.0f;
    bc->target_pos_mm    = 0.0f;
    bc->target_reached   = 0;
    bc->enabled          = 0;
    bc->ball_lost_cnt    = 0;
    bc->settle_start_ms  = 0;
    bc->settled          = 0;
}

/**
 * @brief  设置球目标位置
 */
void Balance_SetTarget(BalanceController *bc, float pos_mm)
{
    bc->target_pos_mm  = pos_mm;
    bc->target_reached  = 0;
    bc->settled         = 0;
    bc->settle_start_ms = 0;
    PID_SetSetpoint(&bc->pos_pid, pos_mm);
}

/**
 * @brief  执行一次控制计算
 */
int32_t Balance_Compute(BalanceController *bc,
                         float ball_pos_mm, float pitch_deg,
                         uint8_t ball_valid, float dt_s)
{
    float pos_output;
    float angle_output;

    if (!bc->enabled) return 0;

    /* ---- 球丢失保护 ---- */
    if (!ball_valid) {
        bc->ball_lost_cnt++;
        if (bc->ball_lost_cnt >= BALL_LOST_MAX_CYCLES) {
            /* 长时间丢失: 输出归零, 电机停止 */
            bc->target_speed = 0.0f;
            PID_Reset(&bc->pos_pid);
            PID_Reset(&bc->angle_pid);
            return 0;
        }
        /* 短暂丢失: 保持上次输出 (防止误动作) */
        return (int32_t)bc->target_speed;
    }
    bc->ball_lost_cnt = 0;

    /* ---- 外环: 位置环 → 目标倾角 ---- */
    pos_output = PID_Compute(&bc->pos_pid, ball_pos_mm, dt_s);
    bc->target_angle_deg = pos_output;

    /* ---- 内环: 倾角环 → 步进速度
     * 将位置环输出的目标倾角设置到倾角环的setpoint ---- */
    PID_SetSetpoint(&bc->angle_pid, bc->target_angle_deg);
    angle_output = PID_Compute(&bc->angle_pid, pitch_deg, dt_s);
    bc->target_speed = angle_output;

    /* ---- 目标到达检测 ---- */
    {
        float pos_err = bc->target_pos_mm - ball_pos_mm;
        float abs_err = (pos_err >= 0) ? pos_err : -pos_err;

        if (abs_err <= BALANCE_TARGET_TOLERANCE_MM) {
            if (!bc->target_reached) {
                bc->settle_start_ms += (uint32_t)(dt_s * 1000.0f);
                if (bc->settle_start_ms >= (TARGET_SETTLE_CYCLES * 10)) {
                    bc->target_reached = 1;
                }
            }
        } else {
            bc->settle_start_ms = 0;
        }
    }

    return (int32_t)bc->target_speed;
}

/**
 * @brief  启用/禁用控制器
 */
void Balance_Enable(BalanceController *bc, uint8_t enable)
{
    bc->enabled = enable;
    if (!enable) {
        PID_Reset(&bc->pos_pid);
        PID_Reset(&bc->angle_pid);
        bc->target_speed    = 0.0f;
        bc->target_angle_deg = 0.0f;
        bc->ball_lost_cnt    = 0;
        bc->target_reached   = 0;
        bc->settled          = 0;
    }
}

/**
 * @brief  在线调整位置环PID
 */
void Balance_SetPosPID(BalanceController *bc, float Kp, float Ki, float Kd)
{
    bc->pos_pid.cfg.Kp = Kp;
    bc->pos_pid.cfg.Ki = Ki;
    bc->pos_pid.cfg.Kd = Kd;
}

/**
 * @brief  在线调整倾角环PID
 */
void Balance_SetAnglePID(BalanceController *bc, float Kp, float Ki, float Kd)
{
    bc->angle_pid.cfg.Kp = Kp;
    bc->angle_pid.cfg.Ki = Ki;
    bc->angle_pid.cfg.Kd = Kd;
}

/**
 * @brief  获取目标是否已到达
 */
uint8_t Balance_IsTargetReached(const BalanceController *bc)
{
    return bc->target_reached;
}

/**
 * @brief  重置控制器
 */
void Balance_Reset(BalanceController *bc)
{
    PID_Reset(&bc->pos_pid);
    PID_Reset(&bc->angle_pid);
    bc->target_speed     = 0.0f;
    bc->target_angle_deg = 0.0f;
    bc->ball_lost_cnt    = 0;
    bc->target_reached   = 0;
    bc->settled          = 0;
    bc->settle_start_ms  = 0;
}
