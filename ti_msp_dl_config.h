/**
 * @file    ti_msp_dl_config.h
 * @brief   MSPM0G3507 DriverLib 硬件配置头文件（TI SysConfig 工具自动生成）
 *
 * 【重要提示】
 *   本文件由 TI SysConfig 图形化配置工具自动生成，不建议手动编辑！
 *   如需修改引脚配置、时钟设置、外设参数，请使用 SysConfig 工具打开
 *   empty.syscfg 文件重新配置，然后重新生成。
 *
 * 【文件作用】
 *   定义项目中所有硬件资源的宏常量，包括：
 *     - CPU 时钟频率
 *     - 引脚组的端口和引脚位定义
 *     - 外设实例选择
 *     - 模块初始化函数声明
 *
 * 【编译器适配】
 *   通过预处理器宏支持三种编译器：
 *     - TI Arm Clang (__ti_version__ 或 __TI_COMPILER_VERSION__)
 *     - IAR EWARM (__IAR_SYSTEMS_ICC__)
 *     - GNU GCC (__GNUC__)
 *   SYSCONFIG_WEAK 宏用于声明弱符号函数（允许用户覆盖自动生成的初始化函数）
 */

/*
 * Copyright (c) 2023, Texas Instruments Incorporated - http://www.ti.com
 * All rights reserved.
 *
 * 该文件包含 TI MSPM0 驱动库所需的宏定义和函数声明。
 * 对于 MSPM0G350X 系列芯片，由 SysConfig 工具生成。
 */

#ifndef ti_msp_dl_config_h
#define ti_msp_dl_config_h

/* ============================================================================
 *  芯片型号宏定义
 * ============================================================================
 * CONFIG_MSPM0G350X → 标识芯片系列为 MSPM0G350X
 * CONFIG_MSPM0G3507 → 标识具体型号为 MSPM0G3507 (128KB Flash, 32KB SRAM, LQFP-64)
 * 这些宏会被 TI DriverLib 内部使用，以选择正确的寄存器定义和外设表
 */
#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

/* ============================================================================
 *  跨编译器弱符号宏定义
 * ============================================================================
 * weak 属性允许用户在自己的代码中重新定义同名函数来覆盖 auto-generated 版本。
 * TI编译器: __attribute__((weak))
 * IAR编译器: __weak
 * GCC编译器: __attribute__((weak))
 */
#if defined(__ti_version__) || defined(__TI_COMPILER_VERSION__)
#define SYSCONFIG_WEAK __attribute__((weak))
#elif defined(__IAR_SYSTEMS_ICC__)
#define SYSCONFIG_WEAK __weak
#elif defined(__GNUC__)
#define SYSCONFIG_WEAK __attribute__((weak))
#endif

/* ---- TI DriverLib 核心头文件 ----
 * msp.h       → MSPM0 设备寄存器定义（CMSIS-Core 兼容）
 * driverlib.h → MSPM0 DriverLib API 函数声明（GPIO, SPI, Timer, SysTick等）
 * dl_core.h   → M0+ 内核相关（SysTick 等 ARM 内核外设）
 */
#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  系统参数定义
 * ============================================================================
 */

/* POWER_STARTUP_DELAY = 16
 * 上电稳定延迟周期数
 * 在 initPower() 中，使能 GPIO 和 Timer 电源后，需要等待一段时间
 * 让电源稳定下来再访问外设寄存器。16 个 CPU 周期足够 32MHz 下的电源稳定。 */
#define POWER_STARTUP_DELAY                                                (16)

/* CPUCLK_FREQ = 32,000,000 (32MHz)
 * CPU 主时钟频率，来自内部 SYSOSC（系统振荡器）的出厂校准值。
 * MSPM0G3507 内部 SYSOSC 标称频率为 32MHz（精度 ±1.5%）。
 *
 * 这个宏在整个工程中被广泛使用：
 *   - SysTick 周期计算：CPUCLK_FREQ / 1000000 = 32 → 1μs 定时分辨率
 *   - delay_us() 延时计算：__us * (CPUCLK_FREQ / 1000000)
 *   - 各种波特率计算（UART, SPI 等） */
#define CPUCLK_FREQ                                                     32000000

/* ============================================================================
 *  LED 引脚定义 — Pin Group: LEDB
 * ============================================================================
 * LEDB 对应开发板上的用户 LED（低电平点亮，高电平熄灭）
 * GPIOB.22, IOMUX PINCM50, 芯片封装引脚 21
 */
/* LED 引脚所在的 GPIO 端口 */
#define LEDB_PORT                                                        (GPIOB)

/* LED 引脚 (PB22) */
#define LEDB_PIN_22_PIN                                         (DL_GPIO_PIN_22)
#define LEDB_PIN_22_IOMUX                                        (IOMUX_PINCM50)

/* ============================================================================
 *  灰度传感器引脚定义 — Pin Group: GrayS
 * ============================================================================
 * 8路灰度传感器通过 3-8 译码方式选择通道：
 *   AD0 (PA14) → 通道选择 bit 0 (LSB) → 输出
 *   AD1 (PA15) → 通道选择 bit 1        → 输出
 *   AD2 (PA16) → 通道选择 bit 2 (MSB) → 输出
 *   OUT (PA17) → 传感器数据输入        → 输入
 * 所有引脚位于 GPIOA 端口
 */
/* 灰度传感器引脚所在的 GPIO 端口 */
#define GrayS_PORT                                                       (GPIOA)

/* AD0 - PA14: 通道选择位0 (LSB), IOMUX PINCM36, 封装引脚 10 */
#define GrayS_PIN_0_PIN                                         (DL_GPIO_PIN_14)
#define GrayS_PIN_0_IOMUX                                        (IOMUX_PINCM36)
/* AD1 - PA15: 通道选择位1, IOMUX PINCM37, 封装引脚 11 */
#define GrayS_PIN_1_PIN                                         (DL_GPIO_PIN_15)
#define GrayS_PIN_1_IOMUX                                        (IOMUX_PINCM37)
/* AD2 - PA16: 通道选择位2 (MSB), IOMUX PINCM38, 封装引脚 12 */
#define GrayS_PIN_2_PIN                                         (DL_GPIO_PIN_16)
#define GrayS_PIN_2_IOMUX                                        (IOMUX_PINCM38)
/* OUT - PA17: 传感器输出数据（输入）, IOMUX PINCM39, 封装引脚 13 */
#define GrayS_PIN_3_PIN                                         (DL_GPIO_PIN_17)
#define GrayS_PIN_3_IOMUX                                        (IOMUX_PINCM39)

/* ============================================================================
 *  TB6612 电机驱动相关引脚定义
 * ============================================================================
 * 使用 TIMA0 定时器作为 PWM 发生器，产生两路独立的 PWM 信号。
 *
 * TIMA0 简介：
 *   TIMA (Timer A) 是 MSPM0 的高级定时器，每个 TIMA 有 4 个 CCP 通道。
 *   本项目使用 CCP0 (PA8) 驱动 Motor A，CCP1 (PA9) 驱动 Motor B。
 *
 * PWM 参数:
 *   时钟: BUSCLK/8 = 4MHz
 *   周期: 1000 计数
 *   频率: 4000Hz / 1000 = 4kHz
 *   占空比范围: 0 ~ 999
 */

/* PWM 电机控制使用的定时器实例 (TIMA0) */
#define PWM_MOTOR_INST                                                   TIMA0
/* CCP0 索引: 对应 TIMA0 的通道 0 → 输出到 PA8 → Motor A PWM */
#define PWM_MOTOR_CCP0_IDX                          (DL_TIMER_CC_0_INDEX)
/* CCP1 索引: 对应 TIMA0 的通道 1 → 输出到 PA9 → Motor B PWM */
#define PWM_MOTOR_CCP1_IDX                          (DL_TIMER_CC_1_INDEX)

/* Motor A PWM 引脚 (PA8)
 * IOMUX PINCM19, 复用功能: TIMA0_CCP0
 * 封装引脚 45 */
#define PWM_MOTOR_A_IOMUX                                      IOMUX_PINCM19
#define PWM_MOTOR_A_FUNC                        IOMUX_PINCM19_PF_TIMA0_CCP0

/* Motor B PWM 引脚 (PA9)
 * IOMUX PINCM20, 复用功能: TIMA0_CCP1
 * 封装引脚 46 */
#define PWM_MOTOR_B_IOMUX                                      IOMUX_PINCM20
#define PWM_MOTOR_B_FUNC                        IOMUX_PINCM20_PF_TIMA0_CCP1

/* ---- TB6612 方向控制引脚 ----
 * 每个电机需要一个 IN1/IN2 对来控制转向:
 *   IN1=1, IN2=0 → 正转 (CW/Forward)
 *   IN1=0, IN2=1 → 反转 (CCW/Reverse)
 *   IN1=0, IN2=0 → 刹车 (Short Brake)
 *   IN1=1, IN2=1 → 刹车 (Short Brake)
 */

/* Motor A 方向控制 */
#define MOTOR_AIN1_PORT                                                  GPIOB  /* PB4 */
#define MOTOR_AIN1_PIN                                           DL_GPIO_PIN_4
#define MOTOR_AIN1_IOMUX                                        IOMUX_PINCM17    /* 封装引脚 37 */

#define MOTOR_AIN2_PORT                                                  GPIOB  /* PB5 */
#define MOTOR_AIN2_PIN                                           DL_GPIO_PIN_5
#define MOTOR_AIN2_IOMUX                                        IOMUX_PINCM18    /* 封装引脚 38 */

/* Motor B 方向控制 */
#define MOTOR_BIN1_PORT                                                  GPIOB  /* PB6 */
#define MOTOR_BIN1_PIN                                           DL_GPIO_PIN_6
#define MOTOR_BIN1_IOMUX                                        IOMUX_PINCM23    /* 封装引脚 43 */

#define MOTOR_BIN2_PORT                                                  GPIOB  /* PB7 */
#define MOTOR_BIN2_PIN                                           DL_GPIO_PIN_7
#define MOTOR_BIN2_IOMUX                                        IOMUX_PINCM24    /* 封装引脚 44 */

/* TB6612 待机控制 (STBY = Standby)
 * STBY=1 → 芯片正常工作
 * STBY=0 → 芯片待机（所有 H 桥输出高阻态, 电机可自由转动）
 *
 * PA12, IOMUX PINCM34, 封装引脚 4 */
#define MOTOR_STBY_PORT                                                  GPIOA
#define MOTOR_STBY_PIN                                          DL_GPIO_PIN_12
#define MOTOR_STBY_IOMUX                                        IOMUX_PINCM34

/* ---- 按键引脚定义 ----
 * KEY (PB21), 外部下拉电阻，按下后为高电平
 * IOMUX PINCM49, 封装引脚 20
 *
 * 初始化配置: 数字输入 + 内部下拉 (DL_GPIO_RESISTOR_PULL_DOWN)
 * 读取方式: DL_GPIO_readPins(KEY_PORT, KEY_PIN) → 0=松开, 1=按下 */
#define KEY_PORT                                                         GPIOB
#define KEY_PIN                                                   DL_GPIO_PIN_21
#define KEY_IOMUX                                                IOMUX_PINCM49

/* ============================================================================
 *  初始化函数声明
 * ============================================================================
 * 这些函数在 ti_msp_dl_config.c 中实现，由 SysConfig 自动生成。
 * 所有函数都声明为 SYSCONFIG_WEAK（弱符号），允许用户在应用代码中覆盖。
 *
 * 调用顺序（在 SYSCFG_DL_init 内部）:
 *   1. SYSCFG_DL_initPower()    → 使能外设电源
 *   2. SYSCFG_DL_GPIO_init()    → 配置 GPIO 引脚
 *   3. SYSCFG_DL_SYSCTL_init()  → 配置系统时钟和低功耗模式
 *   4. SYSCFG_DL_SYSTICK_init() → 配置 SysTick 定时器
 *   5. SYSCFG_DL_PWM_MOTOR_init() → 配置电机 PWM (TIMA0)
 */

/**
 * @brief  系统初始化总入口（调用所有模块初始化函数）
 * @note   必须在 main() 最开始调用，任何外设使用之前
 */
void SYSCFG_DL_init(void);

/**
 * @brief  外设电源初始化
 * @note   复位 GPIOA、GPIOB、TIMA0，然后使能它们的工作电源
 */
void SYSCFG_DL_initPower(void);

/**
 * @brief  GPIO 引脚初始化
 * @note   配置 LED(PB22)、灰度传感器(PA14-17)、PWM(PA8-9)、
 *         电机方向(PB4-7)、STBY(PA12)、按键(PB21) 的引脚模式和初始电平
 */
void SYSCFG_DL_GPIO_init(void);

/**
 * @brief  系统控制 (SYSCTL) 初始化
 * @note   配置 BOR 阈值、SYSOSC 频率（32MHz 出厂校准）、禁用外部晶振和 PLL
 */
void SYSCFG_DL_SYSCTL_init(void);

/**
 * @brief  SysTick 定时器初始化
 * @note   配置为 1μs 分辨率的自由运行计数器（周期 = CPUCLK_FREQ/1e6 = 32）
 */
void SYSCFG_DL_SYSTICK_init(void);

/**
 * @brief  电机 PWM (TIMA0) 初始化
 * @note   配置 TIMA0 为双通道边沿对齐 PWM 模式
 *         时钟: BUSCLK/8 = 4MHz, 周期: 1000, PWM 频率: 4kHz
 */
void SYSCFG_DL_PWM_MOTOR_init(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
