/**
 * @file    encoder.c
 * @brief   编码器驱动 — GPIO 中断脉冲计数
 *
 * 【重要变更】
 *   GPIO 初始化已移至 ti_msp_dl_config.c (SYSCFG_DL_GPIO_init)
 *   GROUP1_IRQHandler 已移至 main.c (统一处理编码器 + MPU6050 中断)
 *   本文件仅负责: 软件初始化 + 速度计算 + 工具函数
 */

#include "encoder.h"

Encoder_Data g_encoder_a = {0};
Encoder_Data g_encoder_b = {0};

void Encoder_Init(void)
{
    /* GPIO 和中断已在 ti_msp_dl_config.c + main.c 中配置
     * 此处仅清零软件状态 */
    g_encoder_a.pulse_count = 0;
    g_encoder_a.last_count  = 0;
    g_encoder_a.delta_pulses = 0;
    g_encoder_a.speed_mm_s  = 0.0f;
    g_encoder_a.distance_mm = 0.0f;

    g_encoder_b.pulse_count = 0;
    g_encoder_b.last_count  = 0;
    g_encoder_b.delta_pulses = 0;
    g_encoder_b.speed_mm_s  = 0.0f;
    g_encoder_b.distance_mm = 0.0f;
}

void Encoder_UpdateSpeed(uint32_t dt_ms)
{
    int32_t delta;

    if (dt_ms == 0) dt_ms = 10;

    /* Motor A (左轮) */
    delta = g_encoder_a.pulse_count - g_encoder_a.last_count;
    g_encoder_a.delta_pulses = delta;
    g_encoder_a.last_count = g_encoder_a.pulse_count;
    g_encoder_a.speed_mm_s = (float)delta * ENCODER_MM_PER_PULSE * 1000.0f / (float)dt_ms;
    g_encoder_a.distance_mm = (float)g_encoder_a.pulse_count * ENCODER_MM_PER_PULSE;

    /* Motor B (右轮) */
    delta = g_encoder_b.pulse_count - g_encoder_b.last_count;
    g_encoder_b.delta_pulses = delta;
    g_encoder_b.last_count = g_encoder_b.pulse_count;
    g_encoder_b.speed_mm_s = (float)delta * ENCODER_MM_PER_PULSE * 1000.0f / (float)dt_ms;
    g_encoder_b.distance_mm = (float)g_encoder_b.pulse_count * ENCODER_MM_PER_PULSE;
}

int32_t Encoder_GetPulsesA(void) { return g_encoder_a.pulse_count; }
int32_t Encoder_GetPulsesB(void) { return g_encoder_b.pulse_count; }

float Encoder_PulsesToMM(int32_t pulses) { return (float)pulses * ENCODER_MM_PER_PULSE; }

int32_t Encoder_MMToPulses(float mm)
{
    if (mm < 0) return (int32_t)(mm / ENCODER_MM_PER_PULSE - 0.5f);
    return (int32_t)(mm / ENCODER_MM_PER_PULSE + 0.5f);
}
