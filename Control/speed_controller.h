/**
 * @file    speed_controller.h
 * @brief   速度控制器 — 双轮独立速度 PID
 *
 * 控制架构:
 *   目标速度 (cm/s) → 速度 PID → PWM 增量 → 叠加到 BASE_PWM → 输出给电机
 *
 * 功能:
 *   - 左右轮独立速度 PID
 *   - EMA 速度滤波
 *   - 斜率限制 (防止 PWM 突变)
 *   - 编码器测速转换
 */

#ifndef __SPEED_CONTROLLER_H
#define __SPEED_CONTROLLER_H

#include <stdint.h>
#include "pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  物理参数 (可根据实际硬件修改)
 * ============================================================================ */

/** 车轮直径 (mm) — 接线文档实测值 */
#define WHEEL_DIAMETER_MM         48.0f

/** 车轮周长 (mm) */
#define WHEEL_CIRCUM_MM           (3.1415926f * WHEEL_DIAMETER_MM)

/** 编码器 PPR (每转脉冲数, 双边沿计数 = 13PPR×20×2 = 520) */
#define ENCODER_PPR               520

/** 编码器单脉冲距离 (mm) */
#define ENCODER_MM_PER_PULSE      (WHEEL_CIRCUM_MM / ENCODER_PPR)

/** 默认 BASE_PWM (开环基准, 范围 0-999) */
#define SPEED_BASE_PWM            400

/** 速度采样周期 (s) */
#define SPEED_SAMPLE_DT           0.01f

/** EMA 滤波系数 (0~1, 越小越平滑) */
#define SPEED_EMA_ALPHA           0.4f

/** PWM 斜率限制 (±ΔPWM / 周期) */
#define SPEED_PWM_SLEW_LIMIT      200

/* ============================================================================
 *  速度 PID 默认参数
 * ============================================================================ */

#define SPEED_KP                  16.0f   /* 增大以快速匹配目标速度 */
#define SPEED_KI                  2.0f    /* 同步增大, 消除稳态误差 */
#define SPEED_KD                  0.0f
#define SPEED_DEADBAND            0.5f    /* cm/s */
#define SPEED_OUTPUT_MAX          550.0f   /* 最大 PWM 增量, 覆盖高速 */
#define SPEED_OUTPUT_MIN          -300.0f  /* 最大 PWM 减量, 覆盖低速爬行 */
#define SPEED_INTEGRAL_MAX        400.0f
#define SPEED_INTEGRAL_MIN        -250.0f
#define SPEED_SEP_THRESHOLD       20.0f    /* cm/s, 偏差超过此值禁用积分 */

/* ============================================================================
 *  速度控制器结构体
 * ============================================================================ */

typedef struct {
    /* PID 控制器 */
    PID_Controller pid;

    /* 编码器数据 */
    int32_t  pulse_count;       /**< 脉冲累计值 (由 ISR 更新) */
    int32_t  last_pulse_count;  /**< 上次快照 */
    int16_t  direction;         /**< 当前方向: 1=正转, -1=反转 */

    /* 速度数据 */
    float    raw_speed_cm_s;    /**< 原始速度 (cm/s) */
    float    filtered_speed;    /**< EMA 滤波后速度 */
    float    total_distance_mm; /**< 累计行驶距离 (mm), 浮点避免截断 */

    /* PWM 输出 */
    int16_t  base_pwm;          /**< 开环基准 PWM */
    int16_t  pid_correction;    /**< PID 修正量 */
    int16_t  current_pwm;       /**< 当前 PWM 输出 (0-999) */

    /* 控制标志 */
    uint8_t  enabled;           /**< 是否使能 PID 控制 */
} SpeedController;

/* ============================================================================
 *  双轮速度控制器
 * ============================================================================ */

typedef struct {
    SpeedController left;
    SpeedController right;

    /* 全局参数 */
    float    target_speed_cm_s; /**< 统一目标速度 (直行) */
    float    left_target;       /**< 左轮目标速度 (cm/s) */
    float    right_target;      /**< 右轮目标速度 (cm/s) */
    int16_t  base_pwm;          /**< 全局基准 PWM */
    uint8_t  mode;              /**< 模式: 0=直行, 1=差速 */
} DualSpeedController;

/* ============================================================================
 *  API 函数
 * ============================================================================ */

/**
 * @brief  初始化双轮速度控制器
 */
void Speed_Init(DualSpeedController *sc, int16_t base_pwm);

/**
 * @brief  设置目标速度 (直行模式, 左右轮同速)
 * @param  sc          双轮速度控制器
 * @param  speed_cm_s  目标速度 (cm/s)
 */
void Speed_SetTarget(DualSpeedController *sc, float speed_cm_s);

/**
 * @brief  设置差速目标 (转弯模式)
 * @param  sc            双轮速度控制器
 * @param  left_cm_s     左轮目标速度 (cm/s)
 * @param  right_cm_s    右轮目标速度 (cm/s)
 */
void Speed_SetDifferential(DualSpeedController *sc,
    float left_cm_s, float right_cm_s);

/**
 * @brief  更新编码器脉冲 (由 ISR 或主循环调用)
 * @param  sc             双轮速度控制器
 * @param  left_pulses    左轮新增脉冲数
 * @param  right_pulses   右轮新增脉冲数
 * @param  left_dir       左轮方向 (1=正转, -1=反转)
 * @param  right_dir      右轮方向 (1=正转, -1=反转)
 */
void Speed_UpdateEncoders(DualSpeedController *sc,
    int32_t left_pulses, int32_t right_pulses,
    int16_t left_dir, int16_t right_dir);

/**
 * @brief  执行一次速度 PID 控制 (每 10ms 调用)
 * @param  sc     双轮速度控制器
 * @param  dt     时间间隔 (s), 通常 0.01
 * @param  pwm_a  [out] 电机A (左) PWM 值 (0-999)
 * @param  pwm_b  [out] 电机B (右) PWM 值 (0-999)
 */
void Speed_ControlUpdate(DualSpeedController *sc, float dt,
    int16_t *pwm_a, int16_t *pwm_b);

/**
 * @brief  停止速度控制 (PWM=0, 刹车)
 */
void Speed_Stop(DualSpeedController *sc);

/**
 * @brief  使能/禁用 PID
 */
void Speed_SetEnabled(DualSpeedController *sc, uint8_t enabled);

/**
 * @brief  重置累计距离
 */
void Speed_ResetDistance(DualSpeedController *sc);

/**
 * @brief  获取左轮已行驶距离 (mm)
 */
int32_t Speed_GetLeftDistance(const DualSpeedController *sc);

/**
 * @brief  获取右轮已行驶距离 (mm)
 */
int32_t Speed_GetRightDistance(const DualSpeedController *sc);

/**
 * @brief  获取平均行驶距离 (mm)
 */
int32_t Speed_GetAverageDistance(const DualSpeedController *sc);

/**
 * @brief  获取左轮滤波速度 (cm/s × 10, 即 mm/s)
 */
int16_t Speed_GetLeftSpeed_x10(const DualSpeedController *sc);

/**
 * @brief  获取右轮滤波速度 (cm/s × 10, 即 mm/s)
 */
int16_t Speed_GetRightSpeed_x10(const DualSpeedController *sc);

#ifdef __cplusplus
}
#endif

#endif /* __SPEED_CONTROLLER_H */
