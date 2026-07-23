/**
 * @file    delay.h
 * @brief   基于 SysTick 的精确延时函数头文件（MSPM0G3507）
 *
 * 【延时原理】
 *   利用 ARM Cortex-M0+ 内核自带的 SysTick（系统滴答定时器）24位向下计数器
 *   来实现微秒和毫秒级的精确延时。
 *
 *   SysTick 配置:
 *     - 时钟源: CPUCLK = 32MHz
 *     - 重载值: CPUCLK_FREQ/1e6 = 32
 *     - 分辨率: 1μs (每 32 个 CPU 周期递减一次)
 *     - 计数方式: 从 LOAD 向下递减到 0，然后重新加载
 *
 * 【SysTick 寄存器说明】
 *   SysTick->LOAD  = 重载值（32）
 *   SysTick->VAL   = 当前计数值（从 32 向下递减，到 0 后自动重载）
 *   SysTick->CTRL  = 控制寄存器（使能、时钟源、中断使能）
 *
 * 【延时方法: 轮询法 vs 中断法】
 *   本驱动使用轮询法: 在循环中不断读取 SysTick->VAL 并累积已过去的计数，
 *   达到目标计数值后退出。优点是不需要中断，适合裸机简单场景。
 *   缺点是在延时期间 CPU 被完全占用（无法干别的事）。
 */

#ifndef _DELAY_H
#define _DELAY_H

#include <stdint.h>
#include "ti_msp_dl_config.h"

/**
 * @brief  精确微秒延时（轮询 SysTick 计数器实现）
 * @param  __us  延时的微秒数
 * @note   最大延时受 SysTick 24位计数器限制: ~16.78 秒
 *         延时精度: ±1μs @ 32MHz (忽略函数调用开销)
 *         函数期间禁止中断（否则可能延长实际延时）
 */
void delay_us(unsigned long __us);

/**
 * @brief  精确毫秒延时
 * @param  ms  延时的毫秒数
 * @note   内部调用 delay_us(ms * 1000)
 *         最大延时受 delay_us 限制: ~16777 ms ≈ 16.8 秒
 *         如需更长延时，请多次调用
 */
void delay_ms(unsigned long ms);

#endif /* _DELAY_H */
