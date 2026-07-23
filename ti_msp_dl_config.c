/**
 * @file    ti_msp_dl_config.c
 * @brief   MSPM0G3507 DriverLib 硬件配置实现（TI SysConfig 工具自动生成）
 *
 * 【重要提示】
 *   本文件由 TI SysConfig 图形化配置工具自动生成，不建议手动编辑！
 *   如需修改引脚配置、时钟设置、外设参数，请使用 SysConfig 工具打开
 *   empty.syscfg 文件重新配置，然后重新生成。
 *
 * 【文件内容】
 *   包含以下初始化函数的实现（全部声明为弱符号，可被用户覆盖）：
 *     1. SYSCFG_DL_init()        — 硬件初始化总入口
 *     2. SYSCFG_DL_initPower()   — 外设电源使能
 *     3. SYSCFG_DL_GPIO_init()   — GPIO 引脚配置
 *     4. SYSCFG_DL_SYSCTL_init() — 系统时钟和低功耗配置
 *     5. SYSCFG_DL_SYSTICK_init()— SysTick 定时器配置
 *     6. SYSCFG_DL_PWM_MOTOR_init()— 电机 PWM 配置
 *
 * 【初始化流程】
 *   上电复位 → __main (C运行时) → main() → SYSCFG_DL_init()
 *                                            ├─ initPower()     [电源]
 *                                            ├─ GPIO_init()     [引脚]
 *                                            ├─ SYSCTL_init()   [时钟]
 *                                            ├─ SYSTICK_init()  [定时]
 *                                            └─ PWM_MOTOR_init()[PWM]
 */

/*
 * Copyright (c) 2023, Texas Instruments Incorporated
 * All rights reserved.
 */

#include "ti_msp_dl_config.h"

/* ============================================================================
 *  1. SYSCFG_DL_init() — 硬件初始化总入口
 * ============================================================================
 * 这是整个项目硬件初始化的统一入口，严格按照以下顺序调用各模块初始化：
 *
 *   顺序   函数                原因
 *   ────  ───────────────────  ──────────────────────────────
 *    1    initPower()          必须先供电，否则 GPIO/Timer 无法访问
 *    2    GPIO_init()          GPIO 配置独立，但需在 Timer 之前
 *    3    SYSCTL_init()        时钟配置应在任何时序依赖的外设之前
 *    4    SYSTICK_init()       SysTick 依赖 CPUCLK 频率，需在 SYSCTL 之后
 *    5    PWM_MOTOR_init()     最后（TIMA0 依赖 GPIO 和时钟配置完成）
 *
 * 声明为 SYSCONFIG_WEAK 意味着：如果用户在应用代码中重新定义了
 * 同名函数，编译器会用用户版本替代此处的自动生成版本。
 * 这对于需要自定义硬件初始化的高级用户非常有用。
 */
SYSCONFIG_WEAK void SYSCFG_DL_init(void)
{
    SYSCFG_DL_initPower();      /* 步骤1: 外设电源使能 */
    SYSCFG_DL_GPIO_init();      /* 步骤2: GPIO 引脚配置 */
    /* 以下为各外设模块的专用初始化 */
    SYSCFG_DL_SYSCTL_init();    /* 步骤3: 系统时钟配置 */
    SYSCFG_DL_SYSTICK_init();   /* 步骤4: SysTick 1μs 定时器 */
    SYSCFG_DL_PWM_MOTOR_init(); /* 步骤5: TIMA0 PWM 初始化 */
}

/* ============================================================================
 *  2. SYSCFG_DL_initPower() — 外设电源使能
 * ============================================================================
 * MSPM0G3507 采用电源门控 (Power Gating) 技术，每个外设模块都可以
 * 独立开关电源以节省功耗。在使用外设之前，必须先调用 enablePower()。
 *
 * 操作步骤:
 *   1. DL_GPIO_reset()    → 将 GPIO 模块恢复到上电默认状态
 *   2. DL_Timer_reset()   → 将 Timer 模块恢复到上电默认状态
 *   3. DL_XXX_enablePower() → 打开模块电源开关
 *   4. delay_cycles(16)  → 等待电源稳定（16个CPU周期 ≈ 0.5μs@32MHz）
 *
 * 本项目使能的模块:
 *   GPIOA  — 灰度传感器 (PA14-17), STBY (PA12), PWM (PA8-9), SWD (PA19-20)
 *   GPIOB  — LCD (PB8-11,14,26), 电机方向 (PB4-7), LED (PB22), 按键 (PB21)
 *   TIMA0  — 电机 PWM 发生器
 */
SYSCONFIG_WEAK void SYSCFG_DL_initPower(void)
{
    /* 复位 GPIO 模块到默认状态（清除所有配置） */
    DL_GPIO_reset(GPIOA);
    DL_GPIO_reset(GPIOB);
    /* 复位 TIMA0 到默认状态 */
    DL_Timer_reset(PWM_MOTOR_INST);

    /* 使能各外设模块的电源 */
    DL_GPIO_enablePower(GPIOA);           /* GPIO A 端口电源 */
    DL_GPIO_enablePower(GPIOB);           /* GPIO B 端口电源 */
    DL_Timer_enablePower(PWM_MOTOR_INST); /* TIMA0 定时器电源 */

    /* 等待电源稳定
     * delay_cycles() 是 TI DriverLib 提供的精确 CPU 周期延时函数
     * 16 个周期的等待足以让内部 LDO 和电源门控开关稳定 */
    delay_cycles(POWER_STARTUP_DELAY);    /* 16 个 CPU 周期 */
}

/* ============================================================================
 *  3. SYSCFG_DL_GPIO_init() — GPIO 引脚配置
 * ============================================================================
 * 按照 SysConfig 中定义的引脚分组，逐一配置每个 GPIO 引脚的工作模式。
 *
 * GPIO 模式类型:
 *   - initDigitalOutput(IOMUX)         → 数字输出
 *   - initDigitalInputFeatures(...)     → 数字输入（可配置上拉/下拉/迟滞等）
 *   - initPeripheralOutputFunction(...) → 外设功能输出（如 PWM, SPI）
 *
 * 配置顺序: 初始化模式 → 设置默认电平 → 使能输出驱动
 *
 * 本函数配置的引脚分组:
 *   1. LEDB      (PB22)  → 数字输出, 默认低(灭)
 *   2. GrayS     灰度传感器 (PA14-17) → AD0-AD2 数字输出, OUT 数字输入
 *   3. PWM_MOTOR (PA8-9) → TIMA0 外设功能输出
 *   4. Motor Dir  (PB4-7)  → 数字输出, 默认低(刹车)
 *   5. STBY       (PA12)   → 数字输出, 默认低(待机)
 *   6. KEY        (PB21)   → 数字输入 + 内部下拉
 */
SYSCONFIG_WEAK void SYSCFG_DL_GPIO_init(void)
{
    /* ---- 分组1: LED (PB22) ----
     * 配置为数字输出，默认熄灭（低电平）
     * 注意：LED 为低电平点亮（灌电流驱动） */
    DL_GPIO_initDigitalOutput(LEDB_PIN_22_IOMUX);
    DL_GPIO_clearPins(LEDB_PORT, LEDB_PIN_22_PIN);  /* 默认: LED 灭 */
    DL_GPIO_enableOutput(LEDB_PORT, LEDB_PIN_22_PIN);

    /* ---- 分组2: 灰度传感器 GPIO (PA14-PA17) ----
     * AD0(PA14), AD1(PA15), AD2(PA16) → 数字输出（通道选择信号）
     * OUT(PA17) → 数字输入（传感器数据，无上拉/下拉，无迟滞）
     *
     * 注意: 传感器输出为开漏输出，需要外部上拉电阻（传感器模块自带）
     * 迟滞关闭: 传感器信号为数字电平，不需要施密特触发 */
    /* 通道选择引脚（输出） */
    DL_GPIO_initDigitalOutput(GrayS_PIN_0_IOMUX);   /* AD0 - PA14 */
    DL_GPIO_initDigitalOutput(GrayS_PIN_1_IOMUX);   /* AD1 - PA15 */
    DL_GPIO_initDigitalOutput(GrayS_PIN_2_IOMUX);   /* AD2 - PA16 */

    /* 传感器数据输入引脚（输入, 无上下拉, 无迟滞） */
    DL_GPIO_initDigitalInputFeatures(GrayS_PIN_3_IOMUX,
        DL_GPIO_INVERSION_DISABLE,      /* 不翻转输入电平 */
        DL_GPIO_RESISTOR_NONE,          /* 无内部上拉/下拉（传感器模块自带） */
        DL_GPIO_HYSTERESIS_DISABLE,     /* 禁用施密特迟滞 */
        DL_GPIO_WAKEUP_DISABLE);        /* 不作为唤醒源 */

    /* 清除通道选择引脚的输出并使其能 */
    DL_GPIO_clearPins(GrayS_PORT, GrayS_PIN_0_PIN |
        GrayS_PIN_1_PIN |
        GrayS_PIN_2_PIN);               /* 默认通道 0 (AD2AD1AD0=000) */
    DL_GPIO_enableOutput(GrayS_PORT, GrayS_PIN_0_PIN |
        GrayS_PIN_1_PIN |
        GrayS_PIN_2_PIN);

    /* ---- 分组3: 电机 PWM 输出引脚 (PA8/PA9) ----
     * 配置为 TIMA0 外设功能输出
     * PA8 → TIMA0_CCP0 (Motor A PWM)
     * PA9 → TIMA0_CCP1 (Motor B PWM)
     * 这两个引脚不由 GPIO 直接控制，而由 TIMA0 定时器自动输出 PWM 波形 */
    DL_GPIO_initPeripheralOutputFunction(
        PWM_MOTOR_A_IOMUX, PWM_MOTOR_A_FUNC);    /* PA8 → TIMA0_CCP0 */
    DL_GPIO_initPeripheralOutputFunction(
        PWM_MOTOR_B_IOMUX, PWM_MOTOR_B_FUNC);    /* PA9 → TIMA0_CCP1 */

    /* ---- 分组4: TB6612 方向控制引脚 (PB4-PB7) + 待机 (PA12) ----
     * 全部配置为数字输出，默认低电平（刹车+待机状态）
     * 启动电机前需先设置方向和 STBY，再输出 PWM */
    DL_GPIO_initDigitalOutput(MOTOR_AIN1_IOMUX);   /* AIN1 - PB4 */
    DL_GPIO_initDigitalOutput(MOTOR_AIN2_IOMUX);   /* AIN2 - PB5 */
    DL_GPIO_initDigitalOutput(MOTOR_BIN1_IOMUX);   /* BIN1 - PB6 */
    DL_GPIO_initDigitalOutput(MOTOR_BIN2_IOMUX);   /* BIN2 - PB7 */
    DL_GPIO_initDigitalOutput(MOTOR_STBY_IOMUX);   /* STBY - PA12 */

    /* 清除方向控制引脚 (PB4-7 在 GPIOB 端口上)
     * 默认: AIN1=AIN2=0 → Motor A 刹车
     *       BIN1=BIN2=0 → Motor B 刹车 */
    DL_GPIO_clearPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN |
        MOTOR_AIN2_PIN | MOTOR_BIN1_PIN | MOTOR_BIN2_PIN);
    DL_GPIO_enableOutput(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN |
        MOTOR_AIN2_PIN | MOTOR_BIN1_PIN | MOTOR_BIN2_PIN);

    /* 清除 STBY (PA12 在 GPIOA 端口上)
     * 默认: STBY=0 → TB6612 待机状态, H桥输出高阻态 */
    DL_GPIO_clearPins(MOTOR_STBY_PORT, MOTOR_STBY_PIN);
    DL_GPIO_enableOutput(MOTOR_STBY_PORT, MOTOR_STBY_PIN);

    /* ---- 分组5: 按键引脚 (PB21) ----
     * 配置: 数字输入 + 内部下拉电阻
     * 按下 = HIGH (外部电源通过按键接通), 松开 = LOW (内部下拉拉到 GND)
     *
     * DL_GPIO_RESISTOR_PULL_DOWN: 内置下拉电阻 (~40kΩ 典型值)
     * 迟滞关闭: 按键信号是干净的数字信号，不需要施密特去抖（软件做去抖） */
    DL_GPIO_initDigitalInputFeatures(KEY_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_DOWN,      /* 内部下拉 → 默认读到 0 */
        DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);
}

/* ============================================================================
 *  4. SYSCFG_DL_SYSCTL_init() — 系统时钟初始化
 * ============================================================================
 * MSPM0G3507 的时钟树结构:
 *
 *   SYSOSC (32MHz, ±1.5%)  ─┬─→ MCLK (CPU时钟)
 *   内部振荡器               ├─→ BUSCLK (总线时钟 = MCLK/1)
 *                           ├─→ ULPCLK (超低功耗时钟)
 *                           └─→ 各外设时钟 (SPI, Timer, UART...)
 *
 * 本项目的时钟配置:
 *   - 时钟源: SYSOSC 出厂校准频率 (32MHz)
 *   - 禁用外部高速晶振 (HFXT, 未焊接)
 *   - 禁用 PLL (SYSPLL, 不需要更高频率)
 *   - MCLK = BUSCLK = 32MHz (不分频)
 *   - ULPCLK = SYSOSC (不分频), 用于低功耗外设
 *   - 低功耗模式: SLEEP0 (仅暂停CPU，外设全速运行)
 *   - BOR (掉电复位) 阈值: Level 0 (最低阈值，约1.4V)
 */
SYSCONFIG_WEAK void SYSCFG_DL_SYSCTL_init(void)
{
    /* BOR 阈值设置
     * BOR (Brown-Out Reset) 用于监测电源电压，低于阈值时自动复位 MCU
     * LEVEL_0 = 最低阈值 (~1.4V)，适合电池供电场景，允许更低的放电深度 */
    DL_SYSCTL_setBORThreshold(DL_SYSCTL_BOR_THRESHOLD_LEVEL_0);

    /* 设置 SYSOSC 频率为出厂校准频率 (32MHz)
     * FREQ_BASE = 使用芯片出厂时校准的基准频率（精度 ±1.5%）
     * 每个芯片在TI工厂都单独校准过，校准值存储在工厂Flash区域 */
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);

    /* 禁用外部高速晶振 (HFXT)
     * 天猛星开发板未焊接外部晶振，因此必须禁用 */
    DL_SYSCTL_disableHFXT();

    /* 禁用系统 PLL
     * PLL 可以将 SYSOSC 倍频到更高频率（最高 80MHz）
     * 本项目 32MHz 已经够用，不需要 PLL 倍频 */
    DL_SYSCTL_disableSYSPLL();

    /* 设置超低功耗时钟分频器
     * ULPCLK 用于 BOR、看门狗等超低功耗外设
     * DIV_1 = 不分频, ULPCLK = SYSOSC = 32MHz
     * 高频率的 ULPCLK 有利于提高低功耗外设的响应速度 */
    DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_1);

    /* 设置 MCLK 分频器
     * MCLK_DIVIDER_DISABLE = 不分频, MCLK = SYSOSC = 32MHz
     * BUSCLK 跟随 MCLK，所以 BUSCLK 也是 32MHz
     *
     * 可选分频值: DIV_1=2, DIV_2=4, DIV_3=8, DIV_4=16... 用于降低功耗 */
    DL_SYSCTL_setMCLKDivider(DL_SYSCTL_MCLK_DIVIDER_DISABLE);

    /* 低功耗模式配置在 SysConfig 中设为 SLEEP0
     * SLEEP0: 仅暂停 CPU 内核，所有外设继续全速运行
     * SLEEP1: 停止 CPU + 高速外设，保留低速外设
     * SLEEP2: 停止所有时钟，仅保留 IO 状态
     * 本项目不使用低功耗模式，此配置为默认值 */
}

/* ============================================================================
 *  5. SYSCFG_DL_SYSTICK_init() — SysTick 定时器初始化
 * ============================================================================
 * SysTick 是 ARM Cortex-M0+ 内核自带的 24 位向下计数定时器。
 *
 * 计算 SysTick 周期:
 *   SysTick_Period = CPUCLK_FREQ / 所需频率
 *                  = 32,000,000 / 1,000,000
 *                  = 32
 *
 * 这意味着:
 *   - SysTick 每 32 个 CPU 周期递减一次
 *   - 每次递减 = 32/32MHz = 1μs
 *   - SysTick 分辨率 = 1μs
 *   - 24位计数器最大延时 ≈ 16,777,216 × 1μs ≈ 16.78 秒
 *
 * 本项目中 SysTick 用于:
 *   1. delay_us() → 精确微秒级延时（轮询 SysTick->VAL）
 *   2. delay_ms() → 精确毫秒级延时（调用 delay_us(ms*1000)）
 */
SYSCONFIG_WEAK void SYSCFG_DL_SYSTICK_init(void)
{
    /* 初始化 SysTick
     * 参数: CPUCLK_FREQ / 1000000 = 32,000,000 / 1,000,000 = 32
     * 设置重载值 (LOAD 寄存器) = 32
     * 设置当前值 (VAL 寄存器) = 32
     * 时钟源 = CPUCLK (32MHz)
     * 中断 = 关闭（本项目使用轮询方式，不使能 SysTick 中断） */
    DL_SYSTICK_init(CPUCLK_FREQ / 1000000);  /* 重载值 = 32 → 1μs 分辨率 */

    /* 使能 SysTick 计数器（开始向下计数）
     * 计数方式: LOAD → 递减 → 到达 0 → 产生 COUNTFLAG → 重新从 LOAD 加载 → ... */
    DL_SYSTICK_enable();
}

/* ============================================================================
 *  6. SYSCFG_DL_PWM_MOTOR_init() — 电机 PWM (TIMA0) 初始化
 * ============================================================================
 * 使用 TIMA0 高级定时器产生两路独立的 PWM 信号来控制两个电机的转速。
 *
 * PWM 参数计算:
 *   PWM 时钟  = BUSCLK / 分频比 = 32MHz / 8 = 4MHz
 *   PWM 周期  = 1000 个时钟
 *   PWM 频率  = 4MHz / 1000 = 4000Hz = 4kHz
 *
 * 为什么选择 4kHz PWM 频率?
 *   - 电机 PWM 常用范围: 1kHz ~ 20kHz
 *   - 太低 (<1kHz): 产生可听噪声（人耳敏感范围 20Hz~20kHz）
 *   - 太高 (>20kHz): 开关损耗增大，MOSFET 发热
 *   - 4kHz 是平衡点：听不到明显噪声，开关损耗可接受
 *
 * 占空比范围: 0 (0% 占空比, 电机停转) ~ 999 (99.9% 占空比, 全速)
 * 占空比计算: duty = (期望百分比 / 100) × 1000
 *   例如: 50% → 500,  75% → 750,  30% → 300
 *
 * 边沿对齐 PWM 说明:
 *   计数器从 0 向上计数到 999，然后重置为 0 并重新开始。
 *   当计数器 < CCP 值时，输出高电平；
 *   当计数器 >= CCP 值时，输出低电平。
 *   CCP=0  → 始终低电平 (0% 占空比)
 *   CCP=500 → 前 50% 高，后 50% 低 (50% 占空比)
 */
SYSCONFIG_WEAK void SYSCFG_DL_PWM_MOTOR_init(void)
{
    /* 定时器时钟配置结构体 */
    DL_Timer_ClockConfig clockCfg;
    /* PWM 模式配置结构体 */
    DL_Timer_PWMConfig    pwmCfg;

    /* 步骤1: 配置定时器时钟
     * 时钟源: BUSCLK (32MHz)
     * 分频比: DIV_8 → 32MHz / 8 = 4MHz
     * 即每个计数周期 = 1/4MHz = 0.25μs */
    clockCfg.clockSel     = DL_TIMER_CLOCK_BUSCLK;
    clockCfg.divideRatio  = DL_TIMER_CLOCK_DIVIDE_8;
    DL_Timer_setClockConfig(PWM_MOTOR_INST, &clockCfg);

    /* 步骤2: 配置 PWM 工作模式
     * period              = 1000 → PWM 周期 = 1000 × 0.25μs = 250μs → 4kHz
     * pwmMode             = EDGE_ALIGN_UP → 边沿对齐向上计数模式
     * isTimerWithFourCC   = false → TIMA0 有 4 个 CCP 通道，本配置使用2个
     * startTimer          = START → 初始化后立即启动计数器 */
    pwmCfg.period         = 1000;
    pwmCfg.pwmMode        = DL_TIMER_PWM_MODE_EDGE_ALIGN_UP;
//    pwmCfg.isTimerWithFourCC = false;
    pwmCfg.startTimer     = DL_TIMER_START;
    DL_Timer_initPWMMode(PWM_MOTOR_INST, &pwmCfg);

    /* 步骤3: 设置 CCP0 和 CCP1 为输出模式
     * DL_TIMER_CC0_OUTPUT → CCP0 作为 PWM 输出 (PA8)
     * DL_TIMER_CC1_OUTPUT → CCP1 作为 PWM 输出 (PA9)
     * CCP2 和 CCP3 不使用，保持默认
     *
     * DL_Timer_setCCPDirection() 的参数是位掩码，可以同时设置多个通道 */
    DL_Timer_setCCPDirection(PWM_MOTOR_INST,
        DL_TIMER_CC0_OUTPUT | DL_TIMER_CC1_OUTPUT);

    /* 步骤4: 设置初始占空比为 0%（电机停止）
     * DL_TimerG_setCaptureCompareValue(实例, 比较值, 通道索引)
     *   比较值 = 0 → 占空比 0%（计数器从未小于 CCP，输出始终低电平）
     *
     * CCP0 → Motor A PWM (PA8), 初值=0
     * CCP1 → Motor B PWM (PA9), 初值=0 */
    DL_TimerG_setCaptureCompareValue(
        PWM_MOTOR_INST, 0, DL_TIMER_CC_0_INDEX);
    DL_TimerG_setCaptureCompareValue(
        PWM_MOTOR_INST, 0, DL_TIMER_CC_1_INDEX);
}
