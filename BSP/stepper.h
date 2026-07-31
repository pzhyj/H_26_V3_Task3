/**
 * @file    stepper.h
 * @brief   MS42CG步进电机驱动 — D36A双路驱动模块 (STEP+DIR+EN三线制)
 *
 * 【硬件连接】
 *   MCU引脚      信号       D36A模块        说明
 *   PA29(PINCM4) STEP1  →  STEP1+        脉冲信号 (TIMG6定时器中断翻转)
 *   PB15(PINCM32) DIR1  →  DIR1+         方向控制 (H=正转, L=反转)
 *   PB16(PINCM33) EN1   →  EN1+          使能控制 (L=使能, H=禁用)
 *   GND           GND   →  STEP1-/DIR1-/EN1-  共地
 *
 * 【步进电机参数 (MS42CG)】
 *   步距角: 1.8° (200步/圈, 整步)
 *   额定电流: 2.0A/相
 *   编码器: 内置增量式 (可选闭环控制)
 *
 * 【D36A驱动模块】
 *   输入电压: 9~36V DC
 *   最大电流: 3.6A/相 (峰值)
 *   细分: 通过DIP开关设置 (默认16细分 = 3200步/圈)
 *   控制接口: STEP+DIR+EN (共阳极接法)
 *
 * 【TIMG6定时器配置】
 *   时钟源: BUSCLK = 80MHz
 *   分频: /1
 *   模式: 周期递减计数器 → 每次归零触发中断, ISR中翻转STEP引脚
 *   步进频率: timer_period = BUSCLK / (2 × step_rate)
 *     - 50kHz: period = 80M/100k = 800
 *     - 1kHz:  period = 80M/2k  = 40000
 *     - 100Hz: period = 80M/200 = 400000
 *
 * 【控制模式】
 *   速度模式: 直接设置步进频率 (step/s), 正=正转, 负=反转
 *   位置模式: 设置目标步数, 梯形加减速自动规划
 */

#ifndef __STEPPER_H
#define __STEPPER_H

#include "ti_msp_dl_config.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  宏定义
 * ============================================================================ */

/** 步进电机最大速度 (step/s) — 16细分下 3200步/圈 */
#define STEPPER_MAX_SPEED           50000

/** 步进电机最小速度 (step/s) — 低于此值停止 */
#define STEPPER_MIN_SPEED           10

/** 默认加速度 (step/s²) — 梯形加减速 */
#define STEPPER_DEFAULT_ACCEL       100000

/** 步进电机零位 (水平位置, 步数) */
#define STEPPER_ZERO_STEPS          0

/** 步进电机行程范围 (±步数) — 受机械结构限制 */
#define STEPPER_MAX_STEPS           50000
#define STEPPER_MIN_STEPS          (-50000)

/** TIMG6默认周期 (当速度为0时, 设置一个大周期避免频繁中断) */
#define STEPPER_TIMER_IDLE_PERIOD   0xFFFFFFFF

/* ============================================================================
 *  方向常量
 * ============================================================================ */

/** DIR引脚电平: 正方向 (球向右滚时, 摆杆右下倾) */
#define STEPPER_DIR_CW              1
/** DIR引脚电平: 反方向 (球向左滚时, 摆杆左下倾) */
#define STEPPER_DIR_CCW             0

/* ============================================================================
 *  控制模式枚举
 * ============================================================================ */

typedef enum {
    STEPPER_MODE_STOP    = 0,   /**< 停止 (EN=高, 电机释放) */
    STEPPER_MODE_SPEED   = 1,   /**< 速度模式 — 恒定步进频率 */
    STEPPER_MODE_POS     = 2,   /**< 位置模式 — 梯形加减速到目标步数 */
} Stepper_Mode;

/* ============================================================================
 *  数据结构
 * ============================================================================ */

typedef struct {
    /* 当前状态 */
    Stepper_Mode mode;           /**< 当前控制模式 */
    int32_t      current_steps;  /**< 当前累计步数 (正=正方向) */
    int32_t      target_steps;   /**< 目标步数 (位置模式) */
    int32_t      step_speed;     /**< 当前步进速度 (step/s, 正=正转, 负=反转) */
    int32_t      target_speed;   /**< 目标步进速度 (step/s, 速度模式) */
    uint8_t      dir;            /**< 当前方向 (0=CCW, 1=CW) */

    /* 梯形加减速参数 */
    int32_t      accel;          /**< 加速度 (step/s²) */
    int32_t      max_speed;      /**< 最大速度 (step/s) */
    int32_t      decel_start;    /**< 开始减速的位置差 */

    /* 定时器周期 */
    uint32_t     timer_period;   /**< 当前TIMG6周期值 */

    /* 编码器反馈 (可选) */
    volatile int32_t enc_pulses; /**< 编码器脉冲累计 (ISR更新) */

    /* 状态标志 */
    uint8_t      enabled;        /**< 使能状态 (1=使能) */
    uint8_t      in_position;    /**< 到位标志 (位置模式) */
} Stepper_State;

/* ============================================================================
 *  API 函数声明
 * ============================================================================ */

/**
 * @brief  步进电机驱动初始化
 * @note   配置GPIO方向、TIMG6定时器、使能NVIC中断
 *         EN初始为高(禁用), STEP初始为低
 *         上电后调用一次
 */
void Stepper_Init(void);

/**
 * @brief  使能步进电机 (EN拉低, 电机上电锁定)
 * @note   调用后电机进入保持力矩状态, 即使速度为0也会锁定位置
 */
void Stepper_Enable(void);

/**
 * @brief  禁用步进电机 (EN拉高, 电机释放)
 * @note   调用后电机断电释放, 可自由转动。省电模式。
 */
void Stepper_Disable(void);

/**
 * @brief  设置步进速度 (速度模式)
 * @param  speed  步进速度 (step/s), 正=正转(CW/DIR高), 负=反转(CCW/DIR低)
 *                范围: -STEPPER_MAX_SPEED ~ +STEPPER_MAX_SPEED
 *                绝对值 < STEPPER_MIN_SPEED 时停止
 * @note   切换到速度模式, 持续以恒定速度运转直到下次调用
 */
void Stepper_SetSpeed(int32_t speed);

/**
 * @brief  设置目标位置 (位置模式)
 * @param  target  目标步数 (相对于零位的绝对位置)
 * @param  speed   最大运行速度 (step/s)
 * @param  accel   加速度 (step/s²)
 * @note   切换到位置模式, 自动梯形加减速到达目标
 *         调用 Stepper_IsDone() 检查是否到位
 */
void Stepper_MoveTo(int32_t target, int32_t speed, int32_t accel);

/**
 * @brief  急停 — 立即停止脉冲输出, 保持当前位置
 * @note   脉冲停止但EN保持低(电机仍锁定), 位置不丢失
 */
void Stepper_Stop(void);

/**
 * @brief  紧急释放 — 停止脉冲 + EN拉高 (电机完全释放)
 * @note   位置可能丢失, 需要重新归零
 */
void Stepper_EmergencyRelease(void);

/**
 * @brief  位置模式是否完成
 * @return 1=已到达目标位置, 0=运动中
 */
uint8_t Stepper_IsDone(void);

/**
 * @brief  获取当前步数
 * @return 累计步数 (相对于上电/归零位置)
 */
int32_t Stepper_GetPosition(void);

/**
 * @brief  归零 — 将当前位置设为步数零点
 * @note   通常在机械调平后调用
 */
void Stepper_SetZero(void);

/**
 * @brief  获取步进电机使能状态
 * @return 1=使能, 0=禁用
 */
uint8_t Stepper_IsEnabled(void);

/**
 * @brief  获取当前步进速度
 * @return 步进速度 (step/s, 正=正转)
 */
int32_t Stepper_GetSpeed(void);

/**
 * @brief  步进电机状态更新 — 位置模式加减速规划
 * @param  dt_ms  距上次调用的时间间隔 (ms, 通常10ms)
 * @note   每个主循环周期调用一次
 *         仅在STEPPER_MODE_POS模式下有效: 动态调整速度实现梯形加减速
 */
void Stepper_Update(uint32_t dt_ms);

#ifdef __cplusplus
}
#endif

#endif /* __STEPPER_H */
