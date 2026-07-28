/**
 * @file    encoder.h
 * @brief   MG310 霍尔编码器驱动 — GPIO 中断脉冲计数
 *
 * 【引脚映射 (与 ti_msp_dl_config.h 一致)】
 *   Motor A (左轮): A相=PA25(双边沿中断), B相=PA31(方向检测, 只读)
 *   Motor B (右轮): A相=PA26(双边沿中断), B相=PA28(方向检测, 只读)
 *
 * 【注意】GPIO 初始化在 ti_msp_dl_config.c 中完成。
 *   ISR (GROUP1_IRQHandler) 在 main.c 中统一处理。
 *   本文件仅提供 Encoder_Init() 用于附加软件初始化 + 数据接口。
 */

#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "ti_msp_dl_config.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 引脚宏直接使用 ti_msp_dl_config.h 中的定义:
 *   ENCODER_A_PORT (GPIOA), ENCODER_A_PIN (DL_GPIO_PIN_25) — 左轮 A相=PA25
 *   ENCODER_B_PORT (GPIOA), ENCODER_B_PIN (DL_GPIO_PIN_26) — 右轮 A相=PA26
 *   ENCODER_A_DIR_PORT (GPIOA), ENCODER_A_DIR_PIN (DL_GPIO_PIN_31) — 左轮 B相=PA31
 *   ENCODER_B_DIR_PORT (GPIOA), ENCODER_B_DIR_PIN (DL_GPIO_PIN_28) — 右轮 B相=PA28
 */

/* ---- 物理参数 ---- */
#define WHEEL_DIAMETER_MM      68.0f
#define WHEEL_CIRCUMFERENCE_MM 213.63f   /* π×68 */
#define ENCODER_PPR            414       /* 双边沿计数: 11PPR×18.8减速比×2边沿≈414 */
#define ENCODER_MM_PER_PULSE   0.517f    /* 实测标定: 1020mm/((1966+1977)/2)=0.5174 */
#define TRACK_WIDTH_MM         220.0f    /* 左右轮中心间距 (用户实测) */

/* ---- 数据结构 ---- */
typedef struct {
    volatile int32_t  pulse_count;
    int32_t           last_count;
    int32_t           delta_pulses;
    float             speed_mm_s;
    float             distance_mm;
} Encoder_Data;

extern Encoder_Data g_encoder_a;
extern Encoder_Data g_encoder_b;

/* ---- API ---- */
void Encoder_Init(void);
void Encoder_UpdateSpeed(uint32_t dt_ms);
int32_t Encoder_GetPulsesA(void);
int32_t Encoder_GetPulsesB(void);
float Encoder_PulsesToMM(int32_t pulses);
int32_t Encoder_MMToPulses(float mm);

#ifdef __cplusplus
}
#endif

#endif
