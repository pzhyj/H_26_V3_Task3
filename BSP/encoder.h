/**
 * @file    encoder.h
 * @brief   MG310 霍尔编码器驱动头文件（GPIO 中断 + 软件计数方案）
 *
 * 【编码器方案】
 *   使用 MSPM0 GPIO 中断 + 软件脉冲计数。原理：
 *   - A 相配置为 GPIO 输入 + 上升沿中断，ISR 中累加/递减脉冲计数
 *   - B 相配置为 GPIO 输入，在 A 相中断时读取 B 相电平来判断方向
 *   - 定时采样脉冲计数的差值来计算转速
 *
 * 【方向判定（正交编码原理）】
 *   正转 (FWD): A 相上升沿时 B 相 = 高电平 → 计数器 +1
 *   反转 (REV): A 相上升沿时 B 相 = 低电平 → 计数器 -1
 *
 * 【引脚映射（不需要改接线，现有接线已满足）】
 *   电机A 编码器: A相=PA27(PINCM60), B相=PA26(PINCM59)
 *   电机B 编码器: A相=PA31(PINCM6),  B相=PA28(PINCM3)
 *
 * 【车轮参数】
 *   直径: 45mm → 周长: π×45 = 141.37 mm
 *   编码器: 334 脉冲/圈（输出轴，减速后）
 *   每脉冲距离: 141.37/334 ≈ 0.423 mm
 *   1 米 ≈ 2363 脉冲
 */

#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "ti_msp_dl_config.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  编码器引脚定义
 * ============================================================================
 * 所有引脚在 GPIOA 上，共享 GROUP1_IRQHandler 中断
 */

/* Motor A 编码器 */
#define ENCODER_A_PORT         GPIOA
#define ENCODER_A_A_PIN        DL_GPIO_PIN_27   /* PA27 - A 相（中断引脚） */
#define ENCODER_A_B_PIN        DL_GPIO_PIN_26   /* PA26 - B 相（方向检测） */
#define ENCODER_A_A_IOMUX      IOMUX_PINCM60
#define ENCODER_A_B_IOMUX      IOMUX_PINCM59

/* Motor B 编码器 */
#define ENCODER_B_PORT         GPIOA
#define ENCODER_B_A_PIN        DL_GPIO_PIN_31   /* PA31 - A 相（中断引脚） */
#define ENCODER_B_B_PIN        DL_GPIO_PIN_28   /* PA28 - B 相（方向检测） */
#define ENCODER_B_A_IOMUX      IOMUX_PINCM6
#define ENCODER_B_B_IOMUX      IOMUX_PINCM3

/* ============================================================================
 *  编码器参数宏
 * ============================================================================
 */

/** 编码器每圈脉冲数（输出轴，减速后） */
#define ENCODER_PPR            334

/** 车轮直径 (mm) */
#define WHEEL_DIAMETER_MM      45.0f

/** 车轮周长 (mm) = π × 45 ≈ 141.37 */
#define WHEEL_CIRCUMFERENCE_MM 141.37f

/** 每脉冲行驶距离 (mm) */
#define ENCODER_MM_PER_PULSE   0.423f

/** 车体轮距 — 左右轮中心间距 (mm) */
#define TRACK_WIDTH_MM         240.0f

/* ============================================================================
 *  编码器数据结构
 * ============================================================================
 */

/**
 * @brief  单个编码器的状态数据
 */
typedef struct {
    volatile int32_t  pulse_count;    /**< 累计脉冲数（正转+1，反转-1） */
    int32_t           last_count;     /**< 上一采样周期的脉冲数（用于算速度） */
    int32_t           delta_pulses;   /**< 本周期脉冲增量 */
    float             speed_rpm;      /**< 当前转速 (RPM) */
    float             speed_mm_s;     /**< 当前线速度 (mm/s) */
    float             distance_mm;    /**< 累计行驶距离 (mm) */
} Encoder_Data_t;

/* ============================================================================
 *  全局编码器数据（供 PID 和 motion 模块直接访问）
 * ============================================================================
 */

/** 电机A（左轮）编码器数据 */
extern Encoder_Data_t g_encoder_a;

/** 电机B（右轮）编码器数据 */
extern Encoder_Data_t g_encoder_b;

/* ============================================================================
 *  函数声明
 * ============================================================================
 */

/**
 * @brief  编码器模块初始化
 * @note   配置 PA26/PA27/PA28/PA31 为 GPIO 输入，
 *         使能 PA27(电机A A相) 和 PA31(电机B A相) 的上升沿中断，
 *         使能 NVIC GROUP1 中断。
 *         PA26 和 PA28 (B相) 仅做输入，不产生中断。
 */
void Encoder_Init(void);

/**
 * @brief  编码器速度更新（在主循环中周期性调用）
 * @param  dt_ms  距离上次调用经过的时间 (毫秒)，推荐 10ms
 * @note   根据脉冲计数差值计算转速和线速度，更新 g_encoder_a/b
 */
void Encoder_UpdateSpeed(uint32_t dt_ms);

/**
 * @brief  获取电机A脉冲数（线程安全读取 volatile 变量）
 * @return 累计脉冲数
 */
int32_t Encoder_GetPulsesA(void);

/**
 * @brief  获取电机B脉冲数
 * @return 累计脉冲数
 */
int32_t Encoder_GetPulsesB(void);

/**
 * @brief  将脉冲差转换为行驶距离 (mm)
 * @param  pulses  脉冲差
 * @return 距离 (mm)
 */
float Encoder_PulsesToMM(int32_t pulses);

/**
 * @brief  将行驶距离 (mm) 转换为目标脉冲数
 * @param  mm  行驶距离 (mm)
 * @return 目标脉冲数
 */
int32_t Encoder_MMToPulses(float mm);

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H__ */
