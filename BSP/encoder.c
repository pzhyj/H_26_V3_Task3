/**
 * @file    encoder.c
 * @brief   MG310 霍尔编码器驱动实现（GPIO 中断 + 软件脉冲计数）
 *
 * 【实现原理】
 *   - 初始化: 配置 4 个编码器引脚为数字输入 + 内部上拉（编码器开漏输出）
 *   - 中断: 只使能两个 A 相引脚 (PA27/PA31) 的上升沿中断
 *   - ISR: GROUP1_IRQHandler 中判断是哪路编码器触发，
 *          读取 B 相电平 → 确定方向 → 更新脉冲计数器
 *   - 速度: Encoder_UpdateSpeed() 周期性调用，差值法算转速
 *
 * 【踩坑点】
 *   - 所有编码器引脚都在 GPIOA，共享 GROUP1 中断线
 *   - ISR 内必须用 DL_GPIO_getEnabledInterruptStatus() 读挂起状态，
 *     而不是 raw register read
 *   - B 相引脚不能启用中断，否则会产生多余中断扰乱计数
 */

#include "encoder.h"
#include <ti/driverlib/m0p/dl_core.h>

/* ============================================================================
 *  全局编码器数据
 * ============================================================================
 */

/** 电机A（左轮）编码器数据 */
Encoder_Data_t g_encoder_a = {0};

/** 电机B（右轮）编码器数据 */
Encoder_Data_t g_encoder_b = {0};

/* ============================================================================
 *  Encoder_Init() — 编码器 GPIO 引脚初始化
 * ============================================================================
 * 配置 PA26/PA27/PA28/PA31：
 *   - A 相 (PA27, PA31): 数字输入 + 上拉 + 上升沿中断
 *   - B 相 (PA26, PA28): 数字输入 + 上拉（仅读取，不中断）
 *
 * 注意: DL_GPIO_initDigitalInputFeatures() 的第 3 个参数是电阻配置。
 *   编码器通常是开漏输出，需要外部或内部上拉。
 *   外部模块可能自带 10kΩ 上拉，内部再上拉也无害（线与）。
 */
void Encoder_Init(void)
{
    /* ---- Motor A 编码器 ----
     * A 相 (PA27): 输入 + 内部上拉 + 禁用迟滞 */
    DL_GPIO_initDigitalInputFeatures(ENCODER_A_A_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP,       /* 内部上拉（编码器开漏兼容） */
        DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);

    /* B 相 (PA26): 输入 + 内部上拉（只读，不中断） */
    DL_GPIO_initDigitalInputFeatures(ENCODER_A_B_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);

    /* ---- Motor B 编码器 ----
     * A 相 (PA31): 输入 + 内部上拉 + 禁用迟滞 */
    DL_GPIO_initDigitalInputFeatures(ENCODER_B_A_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);

    /* B 相 (PA28): 输入 + 内部上拉（只读，不中断） */
    DL_GPIO_initDigitalInputFeatures(ENCODER_B_B_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);

    /* ---- 配置 GPIO 中断边沿检测（POLARITY 寄存器） ----
     * MSPM0 的 GPIO 中断边沿通过 POLARITY 寄存器设置：
     *   每个引脚 2 bits: 00=禁用, 01=上升沿, 10=下降沿, 11=双边沿
     *   POLARITY15_0  → 引脚 0~15
     *   POLARITY31_16 → 引脚 16~31
     *
     * PA27 (A相): 位[22:23] = 01 (上升沿)
     * PA31 (A相): 位[30:31] = 01 (上升沿)
     * PA26, PA28 (B相): 保持 00 (禁用中断) */
    GPIOA->POLARITY31_16 &= ~((0x3UL << 22) | (0x3UL << 30));  /* 清对应位 */
    GPIOA->POLARITY31_16 |=  ((0x1UL << 22) | (0x1UL << 30));  /* 设上升沿 */

    /* ---- 清除可能存在的残留中断标志 ---- */
    DL_GPIO_clearInterruptStatus(GPIOA,
        ENCODER_A_A_PIN | ENCODER_B_A_PIN);

    /* ---- 使能 GPIOA 的引脚中断 ---- */
    DL_GPIO_enableInterrupt(GPIOA,
        ENCODER_A_A_PIN | ENCODER_B_A_PIN);

    /* ---- 使能 NVIC 中断（Cortex-M0+ 中断控制器） ----
     * GPIOA 对应 GROUP1 中断，IRQ 编号 = GPIOA_INT_IRQn */
    NVIC_EnableIRQ(GPIOA_INT_IRQn);
}

/* ============================================================================
 *  GROUP1_IRQHandler() — GPIOA 中断服务函数（编码器脉冲计数）
 * ============================================================================
 * 此 ISR 处理所有 GPIOA 引脚的中断。
 * 目前只有编码器 A 相引脚 (PA27/PA31) 启用了中断，
 * 但将来如果其他 GPIOA 引脚也启用中断，需要在 ISR 中增加对应处理。
 *
 * 【执行时间分析】
 *   平均每 545μs 触发一次（@1837 脉冲/秒），ISR 本身约 25 个 CPU 周期
 *   @ 32MHz ≈ 0.8μs。CPU 占用 < 0.2%，不会影响系统实时性。
 */
void GROUP1_IRQHandler(void)
{
    uint32_t pending;
    uint32_t b_level;

    /* 读取 GPIOA 上当前已使能的中断挂起状态 */
    pending = DL_GPIO_getEnabledInterruptStatus(GPIOA,
        ENCODER_A_A_PIN | ENCODER_B_A_PIN);

    /* ---- 电机A 编码器 (PA27 = A 相) ---- */
    if ((pending & ENCODER_A_A_PIN) != 0) {
        /* 读 B 相 (PA26) 判断方向:
         *   B 相 = 高电平 → 正转 (Forward)  → 计数器 +1
         *   B 相 = 低电平 → 反转 (Reverse)  → 计数器 -1 */
        b_level = DL_GPIO_readPins(ENCODER_A_PORT, ENCODER_A_B_PIN);
        if (b_level != 0) {
            g_encoder_a.pulse_count++;
        } else {
            g_encoder_a.pulse_count--;
        }
        /* 清除 PA27 中断标志 */
        DL_GPIO_clearInterruptStatus(GPIOA, ENCODER_A_A_PIN);
    }

    /* ---- 电机B 编码器 (PA31 = A 相) ---- */
    if ((pending & ENCODER_B_A_PIN) != 0) {
        /* 读 B 相 (PA28) 判断方向 */
        b_level = DL_GPIO_readPins(ENCODER_B_PORT, ENCODER_B_B_PIN);
        if (b_level != 0) {
            g_encoder_b.pulse_count++;
        } else {
            g_encoder_b.pulse_count--;
        }
        /* 清除 PA31 中断标志 */
        DL_GPIO_clearInterruptStatus(GPIOA, ENCODER_B_A_PIN);
    }
}

/* ============================================================================
 *  Encoder_UpdateSpeed() — 周期性的速度计算
 * ============================================================================
 * 在主循环中以固定周期（如 10ms）调用此函数。
 * 通过前后两次脉冲计数的差值计算转速和线速度。
 *
 * 【计算公式】
 *   delta_pulses = 本次脉冲数 - 上次脉冲数
 *   speed_rpm = (delta_pulses / ENCODER_PPR) / (dt_ms / 60000)
 *             = delta_pulses * 60000 / (ENCODER_PPR * dt_ms)
 *   speed_mm_s = (delta_pulses * ENCODER_MM_PER_PULSE) / (dt_ms / 1000)
 *               = delta_pulses * ENCODER_MM_PER_PULSE * 1000 / dt_ms
 *
 *   简化后 (@ ENCODER_PPR=334, dt_ms=10):
 *     speed_rpm  ≈ delta_pulses * 17.96
 *     speed_mm_s ≈ delta_pulses * 0.0423
 *
 * @param  dt_ms  距离上次调用经过的时间 (毫秒)，典型值 10ms
 */
void Encoder_UpdateSpeed(uint32_t dt_ms)
{
    int32_t delta;

    if (dt_ms == 0) dt_ms = 10;  /* 防止除零 */

    /* ---- 电机A 速度更新 ---- */
    delta = g_encoder_a.pulse_count - g_encoder_a.last_count;
    g_encoder_a.delta_pulses = delta;
    g_encoder_a.last_count   = g_encoder_a.pulse_count;

    /* RPM = pulses / PPR / (dt_ms / 60000) */
    g_encoder_a.speed_rpm = (float)delta * 60000.0f
                            / (float)(ENCODER_PPR * dt_ms);

    /* 线速度 (mm/s) = pulses * mm_per_pulse / (dt_ms / 1000) */
    g_encoder_a.speed_mm_s = (float)delta * ENCODER_MM_PER_PULSE * 1000.0f
                             / (float)dt_ms;

    /* 累计行驶距离 */
    g_encoder_a.distance_mm = (float)g_encoder_a.pulse_count
                              * ENCODER_MM_PER_PULSE;

    /* ---- 电机B 速度更新 ---- */
    delta = g_encoder_b.pulse_count - g_encoder_b.last_count;
    g_encoder_b.delta_pulses = delta;
    g_encoder_b.last_count   = g_encoder_b.pulse_count;

    g_encoder_b.speed_rpm = (float)delta * 60000.0f
                            / (float)(ENCODER_PPR * dt_ms);

    g_encoder_b.speed_mm_s = (float)delta * ENCODER_MM_PER_PULSE * 1000.0f
                             / (float)dt_ms;

    g_encoder_b.distance_mm = (float)g_encoder_b.pulse_count
                              * ENCODER_MM_PER_PULSE;
}

/* ============================================================================
 *  工具函数
 * ============================================================================
 */

/**
 * @brief  获取电机A当前累计脉冲数
 */
int32_t Encoder_GetPulsesA(void)
{
    return g_encoder_a.pulse_count;
}

/**
 * @brief  获取电机B当前累计脉冲数
 */
int32_t Encoder_GetPulsesB(void)
{
    return g_encoder_b.pulse_count;
}

/**
 * @brief  脉冲数 → 距离 (mm)
 */
float Encoder_PulsesToMM(int32_t pulses)
{
    return (float)pulses * ENCODER_MM_PER_PULSE;
}

/**
 * @brief  距离 (mm) → 脉冲数
 */
int32_t Encoder_MMToPulses(float mm)
{
    if (mm < 0) {
        return (int32_t)(mm / ENCODER_MM_PER_PULSE - 0.5f);
    }
    return (int32_t)(mm / ENCODER_MM_PER_PULSE + 0.5f);
}
