/**
 * @file    delay.c
 * @brief   基于 SysTick 的精确延时函数实现（MSPM0G3507）
 *
 * 【实现原理详解】
 *   SysTick 是一个 24 位的向下递减计数器，递减到 0 后自动从 LOAD 重新加载。
 *   延时算法通过不断读取 SysTick->VAL 寄存器，累计已消耗的计数，当累计值
 *   达到目标计数后退出。由于 SysTick->VAL 是向下递减的，代码需要处理递减
 *   溢出（即 VAL 从 tnow 减到 0 然后重新加载为 LOAD 的过程）。
 *
 * 【计数器变化示意图】
 *   时间 →
 *   LOAD(32) ─┐                   ┌────────────
 *              │ ↓递减             │ ↑ 重载
 *              │                   │
 *        0 ────┘                   └────────────
 *   读取:    tnow=25              tnow=30
 *   计算:    told-tnow=28-25=3    LOAD-tnow+told=32-30+3=5
 *
 *   两种情况的计数值计算:
 *     Case A (tnow < told): 计数器正常递减，没有溢出
 *          消耗计数 = told - tnow
 *     Case B (tnow >= told): 计数器发生了重载（递减到0后重新加载）
 *          消耗计数 = LOAD - tnow + told (重载前剩余的 + 重载后经过的)
 *
 * 【精度分析】
 *   @ 32MHz CPUCLK, LOAD=32:
 *     - 理论分辨率: 1 μs
 *     - 最小可测量间隔: 1/32MHz ≈ 31.25ns
 *     - 实际精度: 约 ±2μs（含函数调用和 while 循环开销）
 *     - 对延时值 <10μs 的请求精度较差（被开销占主导）
 */

#include "delay.h"

/**
 * @brief  全局延时计数（未在本实现中使用，保留）
 * @note   部分其他延时实现中用于累计系统运行时间
 */
volatile unsigned int delay_times = 0;

/**
 * @brief  精确微秒延时
 * @param  __us  延时微秒数
 * @note   算法步骤:
 *          1. 计算目标计数 = __us × (CPUCLK_FREQ / 1,000,000)
 *                          = __us × 32
 *             (因为每个 SysTick 计数 = 1/32MHz × 32 = 1μs)
 *          2. 记录当前 SysTick->VAL 作为初始参考点
 *          3. 进入循环，反复读取当前 VAL:
 *             a. 如果 VAL 发生了变化:
 *                - VAL < told → 正常递减，累加差值
 *                - VAL >= told → 发生了重载，累加 LOAD-VAL+told
 *                - 更新 told 为新的 VAL 值
 *                - 检查累计值是否 >= 目标值
 *             b. 如果 VAL 未变化，继续等待（自旋）
 *          4. 累计计数值达到目标 → 退出
 *
 *         初始 tcnt=38 是一个经验补偿值:
 *           用于补偿函数入口到第一个 VAL 读取之间的开销（约1-2μs）。
 *           这个值取决于编译优化级别和实际指令序列。
 *           -O3 优化下通常需要 30~50 的补偿。
 */
void delay_us(unsigned long __us)
{
    uint32_t ticks;               /* 目标计数值 */
    uint32_t told, tnow, tcnt = 38; /* 上次VAL, 当前VAL, 累积计数(带入口补偿) */

    /* 步骤1: 计算所需的 SysTick 计数值
     * ticks = 延时微秒数 × (CPU频率 / 1000000)
     *        = __us × 32  (因为 CPUCLK = 32MHz, LOAD = 32) */
    ticks = __us * (CPUCLK_FREQ / 1000000);

    /* 步骤2: 读取当前 SysTick 的 VAL 作为起始参考点 */
    told = SysTick->VAL;

    /* 步骤3: 轮询等待直到累积计数达到目标 */
    while (1)
    {
        /* 读取当前 SysTick 计数值 */
        tnow = SysTick->VAL;

        /* 仅当计数值发生变化时才处理（减少不必要的计算）
         * 在 32MHz 下，VAL 每 1μs 变化一次
         * 这个判断避免了在同一微秒内重复计算 */
        if (tnow != told)
        {
            /* Case A: tnow < told (正常递减，未发生重载)
             * 例如: told=28, tnow=25 → 消耗了 28-25=3 个计数
             * tcnt += told - tnow */
            if (tnow < told)
                tcnt += told - tnow;
            /* Case B: tnow >= told (计数器已重载)
             * 例如: told=3, tnow=30, LOAD=32
             * 消耗了: (LOAD - tnow) + told = (32-30) + 3 = 5 个计数
             * 即重载前消耗 told 个，重载后消耗 (LOAD-tnow) 个 */
            else
                tcnt += SysTick->LOAD - tnow + told;

            /* 更新参考点为当前值 */
            told = tnow;

            /* 累积计数已达到或超过目标 → 延时完成 */
            if (tcnt >= ticks)
                break;
        }
        /* 如果 tnow == told，说明 SysTick 还未递减到下一个值，
         * 继续自旋等待（自旋开销极小，1-2个CPU周期） */
    }
}

/**
 * @brief  精确毫秒延时
 * @param  ms  延时毫秒数
 * @note   直接将毫秒转为微秒调用 delay_us()
 *         delay_us 内部处理大数值，所以 ms*1000 可以安全传递
 *
 *         最大毫秒延时受 delay_us 限制:
 *           24位计数器 / 32 count-per-us ≈ 524287 μs ≈ 524 ms
 *           再乘以 tcnt 累积方式的效率，实际可支持到 ~16秒
 *
 *         对于超过 16 秒的延时，需要在外部做循环调用:
 *           for(int i = 0; i < 10; i++) delay_ms(1000); // 10秒延时
 */
void delay_ms(unsigned long ms)
{
    delay_us(ms * 1000);
}
