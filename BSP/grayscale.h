/**
 * @file    grayscale.h
 * @brief   八路灰度传感器驱动 — 通道选择 + 线位置计算
 *
 * 硬件连接:
 *   AD0 (PA14) → 通道选择 bit0 (LSB)
 *   AD1 (PA15) → 通道选择 bit1
 *   AD2 (PA16) → 通道选择 bit2 (MSB)
 *   OUT (PA17) → 传感器数据输入 (0=白色反射/1=黑色吸收)
 *
 * 传感器特性:
 *   - 传感器模块自带 3-8 译码器，通过 AD0-AD2 选择 8 个通道
 *   - 输出信号: 白色表面(高反射) → OUT=LOW,  黑色表面(吸收) → OUT=HIGH
 *   - 驱动层做信号取反: 返回 1=白色(背景), 0=黑色(线)
 *   - 通道建立时间: ≥50μs
 *   - 8通道完整读取时间: 8 × 50μs = 400μs
 *
 * 线位置算法:
 *   加权平均法: position = Σ(weight[i] × val[i]) / Σ(val[i])
 *   输出范围: -100 (极左) ~ 0 (正中) ~ +100 (极右)
 */

#ifndef __GRAYSCALE_H
#define __GRAYSCALE_H

#include <stdint.h>
#include "ti_msp_dl_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  常量定义
 * ============================================================================ */

/** 传感器通道数 */
#define GRAYSCALE_CHANNELS              8

/** 通道选择稳定延时 (μs) */
#define GRAYSCALE_SETTLE_US             50

/** 差比和差: 分母阻尼 (防边缘发散, 丢线时输出→0) */
#define GRAYSCALE_DAMPING              2

/** 差比和差: 输出放大系数 (补偿阻尼, 保持输出 -50~+50) */
#define GRAYSCALE_SCALE                20

/** 线位置滤波窗口大小 */
#define GRAYSCALE_FILTER_WINDOW         4

/* ============================================================================
 *  GPIO 操作宏
 * ============================================================================ */

#define GS_PIN_WRITE(port, pin, state) do { \
    if (state) DL_GPIO_setPins(port, pin);  \
    else DL_GPIO_clearPins(port, pin);      \
} while(0)

#define GS_AD0_WRITE(state)  GS_PIN_WRITE(GrayS_PORT, GrayS_PIN_0_PIN, state)
#define GS_AD1_WRITE(state)  GS_PIN_WRITE(GrayS_PORT, GrayS_PIN_1_PIN, state)
#define GS_AD2_WRITE(state)  GS_PIN_WRITE(GrayS_PORT, GrayS_PIN_2_PIN, state)
#define GS_OUT_READ()        (!!(DL_GPIO_readPins(GrayS_PORT, GrayS_PIN_3_PIN)))

/* ============================================================================
 *  线位置结构体
 * ============================================================================ */

typedef struct {
    int16_t raw_position;       /**< 当前原始线位置 (-100~+100) */
    int16_t filtered_position;  /**< 滤波后线位置 */
    uint16_t channel_values[GRAYSCALE_CHANNELS]; /**< 8通道原始值 */
    uint8_t line_detected;      /**< 是否检测到线 (至少1个通道=黑) */
    uint8_t line_count;         /**< 检测到黑线的通道数 */
} GrayscaleData;

/* ============================================================================
 *  API 函数
 * ============================================================================ */

/**
 * @brief  灰度传感器初始化 (GPIO 已在 ti_msp_dl_config.c 中配置)
 */
void Grayscale_Init(void);

/**
 * @brief  读取全部 8 通道原始值
 * @param  values  [out] 8 元素数组, 1=白(背景), 0=黑(线)
 */
void Grayscale_ReadAll(uint16_t *values);

/**
 * @brief  读取单个通道值
 * @param  channel  通道号 (0~7)
 * @return 0=黑(线), 1=白(背景)
 */
uint16_t Grayscale_ReadChannel(uint8_t channel);

/**
 * @brief  计算线位置 (差比和差算法)
 *
 * 公式: position = Σ(weight[i]×is_black[i]) / (count_black + DAMPING) × SCALE
 *       DAMPING=2: 分母永不为0, 丢线时输出自然趋近0
 *       SCALE=20: 补偿阻尼带来的缩小, 保持输出范围
 *
 * @param  values  8 通道原始值 (0=黑/线, 1=白/背景)
 * @return 线位置偏差: ~-50(极左) ~ 0(正中) ~ +50(极右)
 *         丢线(全白)时返回 0, line_detected=0 通知上层忽略
 */
int16_t Grayscale_CalcPosition(const uint16_t *values);

/**
 * @brief  更新灰度传感器数据 (读通道 + 算位置 + 滤波)
 * @param  data  [out] 结果结构体
 */
void Grayscale_Update(GrayscaleData *data);

/**
 * @brief  获取8通道可视化字符串 (用于LCD显示)
 * @param  values  8 通道原始值
 * @param  buf     [out] 至少 9 字节的缓冲区
 * @note   输出格式: "■□■□■□■□" (■=线/黑, □=背景/白)
 */
void Grayscale_Visualize(const uint16_t *values, char *buf);

#ifdef __cplusplus
}
#endif

#endif /* __GRAYSCALE_H */
