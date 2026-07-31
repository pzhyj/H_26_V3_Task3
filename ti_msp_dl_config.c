/*
 *  ============ ti_msp_dl_config.c =============
 *  Configured MSPM0 DriverLib module definitions
 *
 *  Based on runstraight_real reference project (SDK 2.04.00.06),
 *  adapted for SDK 2.02.00.05 with extra encoder pins (PA28, PA31).
 */

#include "ti_msp_dl_config.h"

/*
 *  ======== SYSCFG_DL_init ========
 */
SYSCONFIG_WEAK void SYSCFG_DL_init(void)
{
    SYSCFG_DL_initPower();
    SYSCFG_DL_GPIO_init();
    /* Module-Specific Initializations */
    SYSCFG_DL_SYSCTL_init();
    SYSCFG_DL_I2C_0_init();
    /* UART0已移除 - PA10/PA11用于I2C0 */
    SYSCFG_DL_UART_2_init();     /* K230视觉模块 UART2 @921600 */
    SYSCFG_DL_SYSTICK_init();
    SYSCFG_DL_PWM_MOTOR_init();
    /* 注: TIMG6步进电机定时器在 BSP/stepper.c 的 Stepper_Init() 中初始化 */
}

SYSCONFIG_WEAK void SYSCFG_DL_initPower(void)
{
    DL_GPIO_reset(GPIOA);
    DL_GPIO_reset(GPIOB);
    DL_Timer_reset(PWM_MOTOR_INST);
    DL_Timer_reset(STEPPER_TIMER_INST);
    DL_I2C_reset(I2C_0_INST);
    DL_UART_Main_reset(UART_0_INST);
    DL_UART_Main_reset(UART_2_INST);

    DL_GPIO_enablePower(GPIOA);
    DL_GPIO_enablePower(GPIOB);

    /* ⚠️ 步进电机安全状态 — 必须在任何其他初始化之前设置!
     * 复位后GPIO为高阻态, PA29(STEP)/PB15(DIR)/PB16(EN)浮空会导致:
     *   D36A驱动模块输入端感应噪声 → EN误判为低 → STEP收到乱脉冲
     *   → 电机在复位窗口内剧烈抖动
     * 此处第一时间将引脚拉到安全电平, 窗口压缩到微秒级 */
    DL_GPIO_initDigitalOutput(STEPPER_STEP_IOMUX);   /* PA29 */
    DL_GPIO_initDigitalOutput(STEPPER_DIR_IOMUX);    /* PB15 */
    DL_GPIO_initDigitalOutput(STEPPER_EN_IOMUX);     /* PB16 */
    DL_GPIO_clearPins(STEPPER_STEP_PORT, STEPPER_STEP_PIN);  /* STEP=0 */
    DL_GPIO_clearPins(STEPPER_DIR_PORT, STEPPER_DIR_PIN);    /* DIR=0  */
    DL_GPIO_setPins(STEPPER_EN_PORT, STEPPER_EN_PIN);        /* EN=1 禁用! */
    DL_GPIO_enableOutput(STEPPER_STEP_PORT, STEPPER_STEP_PIN);
    DL_GPIO_enableOutput(STEPPER_DIR_PORT, STEPPER_DIR_PIN);
    DL_GPIO_enableOutput(STEPPER_EN_PORT, STEPPER_EN_PIN);

    DL_Timer_enablePower(PWM_MOTOR_INST);
    DL_Timer_enablePower(STEPPER_TIMER_INST);
    DL_I2C_enablePower(I2C_0_INST);
    DL_UART_Main_enablePower(UART_0_INST);
    DL_UART_Main_enablePower(UART_2_INST);

    delay_cycles(POWER_STARTUP_DELAY);
}

SYSCONFIG_WEAK void SYSCFG_DL_GPIO_init(void)
{
    /* ---- I2C0 SDA/SCL (PA0/PA1) ---- */
    DL_GPIO_initPeripheralInputFunctionFeatures(GPIO_I2C_0_IOMUX_SDA,
        GPIO_I2C_0_IOMUX_SDA_FUNC, DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_NONE, DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initPeripheralInputFunctionFeatures(GPIO_I2C_0_IOMUX_SCL,
        GPIO_I2C_0_IOMUX_SCL_FUNC, DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_NONE, DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_enableHiZ(GPIO_I2C_0_IOMUX_SDA);
    DL_GPIO_enableHiZ(GPIO_I2C_0_IOMUX_SCL);

    /* ---- UART0 TX/RX: 已移除 (PA10/PA11 改用于 I2C0) ---- */

    /* ---- LED (PB22) ---- */
    DL_GPIO_initDigitalOutput(LEDB_PIN_22_IOMUX);
    DL_GPIO_clearPins(LEDB_PORT, LEDB_PIN_22_PIN);
    DL_GPIO_enableOutput(LEDB_PORT, LEDB_PIN_22_PIN);

    /* ---- MPU6050 INT (PA27, falling edge) ---- */
    DL_GPIO_initDigitalInputFeatures(MPU6050_INT_PIN_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_DOWN,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_setUpperPinsPolarity(MPU6050_PORT, DL_GPIO_PIN_27_EDGE_FALL);
    DL_GPIO_clearInterruptStatus(MPU6050_PORT, MPU6050_INT_PIN_PIN);
    DL_GPIO_enableInterrupt(MPU6050_PORT, MPU6050_INT_PIN_PIN);

    /* ---- Grayscale Sensor (PA14-17) ---- */
    DL_GPIO_initDigitalOutput(GrayS_PIN_0_IOMUX);
    DL_GPIO_initDigitalOutput(GrayS_PIN_1_IOMUX);
    DL_GPIO_initDigitalOutput(GrayS_PIN_2_IOMUX);
    DL_GPIO_initDigitalInputFeatures(GrayS_PIN_3_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_clearPins(GrayS_PORT, GrayS_PIN_0_PIN |
        GrayS_PIN_1_PIN | GrayS_PIN_2_PIN);
    DL_GPIO_enableOutput(GrayS_PORT, GrayS_PIN_0_PIN |
        GrayS_PIN_1_PIN | GrayS_PIN_2_PIN);

    /* ---- PWM Motor Output (PA8/PA9, TIMA0) ---- */
    DL_GPIO_initPeripheralOutputFunction(
        PWM_MOTOR_A_IOMUX, PWM_MOTOR_A_FUNC);
    DL_GPIO_initPeripheralOutputFunction(
        PWM_MOTOR_B_IOMUX, PWM_MOTOR_B_FUNC);

    /* ---- TB6612 Direction Control (PB4-7) + STBY (PA12) ---- */
    DL_GPIO_initDigitalOutput(MOTOR_AIN1_IOMUX);   /* PB4 */
    DL_GPIO_initDigitalOutput(MOTOR_AIN2_IOMUX);   /* PB5 */
    DL_GPIO_initDigitalOutput(MOTOR_BIN1_IOMUX);   /* PB6 */
    DL_GPIO_initDigitalOutput(MOTOR_BIN2_IOMUX);   /* PB7 */
    DL_GPIO_initDigitalOutput(MOTOR_STBY_IOMUX);   /* PA12 */

    DL_GPIO_clearPins(MOTOR_AIN1_PORT,
        MOTOR_AIN1_PIN | MOTOR_AIN2_PIN |
        MOTOR_BIN1_PIN | MOTOR_BIN2_PIN);
    DL_GPIO_enableOutput(MOTOR_AIN1_PORT,
        MOTOR_AIN1_PIN | MOTOR_AIN2_PIN |
        MOTOR_BIN1_PIN | MOTOR_BIN2_PIN);

    DL_GPIO_clearPins(MOTOR_STBY_PORT, MOTOR_STBY_PIN);
    DL_GPIO_enableOutput(MOTOR_STBY_PORT, MOTOR_STBY_PIN);

    /* ---- Button (PB21, pull-up, 按下=GND=低电平) ---- */
    DL_GPIO_initDigitalInputFeatures(KEY_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);

    /* ---- Hall Encoder (新接线: PA25/PA31=左, PA26/PA28=右) ----
     * Hall 编码器为开漏输出, 需上拉才能产生干净边沿;
     * PULL_DOWN 会吃掉信号, 导致中断极少触发 */
    DL_GPIO_initDigitalInputFeatures(ENCODER_A_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(ENCODER_B_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(ENCODER_A_DIR_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(ENCODER_B_DIR_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);

    /* Both-edge interrupt on encoder A-phase pins (PA25 + PA26) */
    DL_GPIO_setUpperPinsPolarity(ENCODER_A_PORT,
        ENCODER_A_PIN_EDGE | ENCODER_B_PIN_EDGE);
    DL_GPIO_clearInterruptStatus(ENCODER_A_PORT,
        ENCODER_A_PIN | ENCODER_B_PIN);
    DL_GPIO_enableInterrupt(ENCODER_A_PORT,
        ENCODER_A_PIN | ENCODER_B_PIN);

    /* ---- UART2 K230视觉模块 (PA21=TX, PA22=RX) ---- */
    DL_GPIO_initPeripheralOutputFunction(
        GPIO_UART_2_IOMUX_TX, GPIO_UART_2_IOMUX_TX_FUNC);
    DL_GPIO_initPeripheralInputFunctionFeatures(GPIO_UART_2_IOMUX_RX,
        GPIO_UART_2_IOMUX_RX_FUNC, DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_NONE, DL_GPIO_HYSTERESIS_DISABLE,
        DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_enableHiZ(GPIO_UART_2_IOMUX_RX);

    /* ---- 步进电机 STEP/DIR/EN (PA29=STEP, PB15=DIR, PB16=EN) ----
     * STEP初始低电平, DIR初始低(正方向), EN初始高(禁用, 待Stepper_Init使能) */
    DL_GPIO_initDigitalOutput(STEPPER_STEP_IOMUX);
    DL_GPIO_initDigitalOutput(STEPPER_DIR_IOMUX);
    DL_GPIO_initDigitalOutput(STEPPER_EN_IOMUX);
    DL_GPIO_clearPins(STEPPER_STEP_PORT, STEPPER_STEP_PIN);
    DL_GPIO_clearPins(STEPPER_DIR_PORT, STEPPER_DIR_PIN);
    DL_GPIO_setPins(STEPPER_EN_PORT, STEPPER_EN_PIN);     /* EN高=禁用 */
    DL_GPIO_enableOutput(STEPPER_STEP_PORT, STEPPER_STEP_PIN);
    DL_GPIO_enableOutput(STEPPER_DIR_PORT, STEPPER_DIR_PIN);
    DL_GPIO_enableOutput(STEPPER_EN_PORT, STEPPER_EN_PIN);

    /* ---- 步进电机编码器 (PA30=A相, PB0=B相) ----
     * A相: 输入+上拉+双边沿中断, B相: 仅输入(方向判断) */
    DL_GPIO_initDigitalInputFeatures(STEPPER_ENC_A_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(STEPPER_ENC_B_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_setUpperPinsPolarity(STEPPER_ENC_A_PORT,
        DL_GPIO_PIN_30_EDGE_RISE_FALL);
    DL_GPIO_clearInterruptStatus(STEPPER_ENC_A_PORT, STEPPER_ENC_A_PIN);
    DL_GPIO_enableInterrupt(STEPPER_ENC_A_PORT, STEPPER_ENC_A_PIN);
}

/* ============================================================================
 *  SYSCTL — 80MHz PLL (identical to runstraight_real reference)
 * ============================================================================ */
static const DL_SYSCTL_SYSPLLConfig gSYSPLLConfig = {
    .inputFreq              = DL_SYSCTL_SYSPLL_INPUT_FREQ_16_32_MHZ,
    .rDivClk2x              = 1,
    .rDivClk1               = 0,
    .rDivClk0               = 0,
    .enableCLK2x            = DL_SYSCTL_SYSPLL_CLK2X_ENABLE,
    .enableCLK1             = DL_SYSCTL_SYSPLL_CLK1_ENABLE,
    .enableCLK0             = DL_SYSCTL_SYSPLL_CLK0_DISABLE,
    .sysPLLMCLK             = DL_SYSCTL_SYSPLL_MCLK_CLK2X,
    .sysPLLRef              = DL_SYSCTL_SYSPLL_REF_SYSOSC,
    .qDiv                   = 4,
    .pDiv                   = DL_SYSCTL_SYSPLL_PDIV_2
};
SYSCONFIG_WEAK void SYSCFG_DL_SYSCTL_init(void)
{
    DL_SYSCTL_setBORThreshold(DL_SYSCTL_BOR_THRESHOLD_LEVEL_0);
    DL_SYSCTL_setFlashWaitState(DL_SYSCTL_FLASH_WAIT_STATE_2);

    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_SYSCTL_disableHFXT();
    DL_SYSCTL_disableSYSPLL();
    DL_SYSCTL_configSYSPLL((DL_SYSCTL_SYSPLLConfig *) &gSYSPLLConfig);
    DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_2);
    DL_SYSCTL_enableMFCLK();
    DL_SYSCTL_enableMFPCLK();
    DL_SYSCTL_setMFPCLKSource(DL_SYSCTL_MFPCLK_SOURCE_SYSOSC);
    DL_SYSCTL_setMCLKSource(SYSOSC, HSCLK, DL_SYSCTL_HSCLK_SOURCE_SYSPLL);
}

/* ============================================================================
 *  I2C0 — 400kHz for MPU6050
 * ============================================================================ */
static const DL_I2C_ClockConfig gI2C_0ClockConfig = {
    .clockSel = DL_I2C_CLOCK_BUSCLK,
    .divideRatio = DL_I2C_CLOCK_DIVIDE_1,
};
SYSCONFIG_WEAK void SYSCFG_DL_I2C_0_init(void)
{
    DL_I2C_setClockConfig(I2C_0_INST,
        (DL_I2C_ClockConfig *) &gI2C_0ClockConfig);
    DL_I2C_setAnalogGlitchFilterPulseWidth(I2C_0_INST,
        DL_I2C_ANALOG_GLITCH_FILTER_WIDTH_50NS);
    DL_I2C_enableAnalogGlitchFilter(I2C_0_INST);

    DL_I2C_resetControllerTransfer(I2C_0_INST);
    DL_I2C_setTimerPeriod(I2C_0_INST, 9);

    DL_I2C_setControllerTXFIFOThreshold(I2C_0_INST, DL_I2C_TX_FIFO_LEVEL_EMPTY);
    DL_I2C_setControllerRXFIFOThreshold(I2C_0_INST, DL_I2C_RX_FIFO_LEVEL_BYTES_1);
    DL_I2C_enableControllerClockStretching(I2C_0_INST);

    DL_I2C_enableController(I2C_0_INST);
}

/* ============================================================================
 *  UART0 — 115200 8N1
 * ============================================================================ */
static const DL_UART_Main_ClockConfig gUART_0ClockConfig = {
    .clockSel    = DL_UART_MAIN_CLOCK_BUSCLK,
    .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1
};
static const DL_UART_Main_Config gUART_0Config = {
    .mode        = DL_UART_MAIN_MODE_NORMAL,
    .direction   = DL_UART_MAIN_DIRECTION_TX_RX,
    .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
    .parity      = DL_UART_MAIN_PARITY_NONE,
    .wordLength  = DL_UART_MAIN_WORD_LENGTH_8_BITS,
    .stopBits    = DL_UART_MAIN_STOP_BITS_ONE
};
SYSCONFIG_WEAK void SYSCFG_DL_UART_0_init(void)
{
    DL_UART_Main_setClockConfig(UART_0_INST, (DL_UART_Main_ClockConfig *) &gUART_0ClockConfig);
    DL_UART_Main_init(UART_0_INST, (DL_UART_Main_Config *) &gUART_0Config);
    DL_UART_Main_setOversampling(UART_0_INST, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_Main_setBaudRateDivisor(UART_0_INST,
        UART_0_IBRD_40_MHZ_115200_BAUD, UART_0_FBRD_40_MHZ_115200_BAUD);

    DL_UART_Main_enableFIFOs(UART_0_INST);
    DL_UART_Main_setRXFIFOThreshold(UART_0_INST, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setTXFIFOThreshold(UART_0_INST, DL_UART_TX_FIFO_LEVEL_1_2_EMPTY);

    DL_UART_Main_enable(UART_0_INST);
}

/* ============================================================================
 *  UART2 — 921600 8N1 — K230视觉模块通信
 * ============================================================================ */
static const DL_UART_Main_ClockConfig gUART_2ClockConfig = {
    .clockSel    = DL_UART_MAIN_CLOCK_BUSCLK,
    .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1
};
static const DL_UART_Main_Config gUART_2Config = {
    .mode        = DL_UART_MAIN_MODE_NORMAL,
    .direction   = DL_UART_MAIN_DIRECTION_TX_RX,
    .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
    .parity      = DL_UART_MAIN_PARITY_NONE,
    .wordLength  = DL_UART_MAIN_WORD_LENGTH_8_BITS,
    .stopBits    = DL_UART_MAIN_STOP_BITS_ONE
};
SYSCONFIG_WEAK void SYSCFG_DL_UART_2_init(void)
{
    DL_UART_Main_setClockConfig(UART_2_INST,
        (DL_UART_Main_ClockConfig *) &gUART_2ClockConfig);
    DL_UART_Main_init(UART_2_INST, (DL_UART_Main_Config *) &gUART_2Config);
    DL_UART_Main_setOversampling(UART_2_INST, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_Main_setBaudRateDivisor(UART_2_INST,
        UART_2_IBRD_40_MHZ_921600_BAUD, UART_2_FBRD_40_MHZ_921600_BAUD);

    DL_UART_Main_enableFIFOs(UART_2_INST);
    DL_UART_Main_setRXFIFOThreshold(UART_2_INST,
        DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setTXFIFOThreshold(UART_2_INST,
        DL_UART_TX_FIFO_LEVEL_1_2_EMPTY);

    DL_UART_Main_enable(UART_2_INST);
}

/* ============================================================================
 *  SysTick — 1ms interrupt
 * ============================================================================ */
SYSCONFIG_WEAK void SYSCFG_DL_SYSTICK_init(void)
{
    DL_SYSTICK_init(80000);  /* 1ms @ 80MHz */
    DL_SYSTICK_enableInterrupt();
    DL_SYSTICK_enable();
}

/* ============================================================================
 *  PWM Motor — TIMA0, 10kHz
 * ============================================================================ */
SYSCONFIG_WEAK void SYSCFG_DL_PWM_MOTOR_init(void)
{
    DL_Timer_ClockConfig clockCfg;
    DL_Timer_PWMConfig    pwmCfg;

    clockCfg.clockSel     = DL_TIMER_CLOCK_BUSCLK;
    clockCfg.divideRatio  = DL_TIMER_CLOCK_DIVIDE_8;
    DL_Timer_setClockConfig(PWM_MOTOR_INST, &clockCfg);

    pwmCfg.period         = 1000;
    pwmCfg.pwmMode        = DL_TIMER_PWM_MODE_EDGE_ALIGN_UP;
    pwmCfg.isTimerWithFourCC = false;
    pwmCfg.startTimer     = DL_TIMER_START;
    DL_Timer_initPWMMode(PWM_MOTOR_INST, &pwmCfg);

    DL_Timer_setCCPDirection(PWM_MOTOR_INST,
        DL_TIMER_CC0_OUTPUT | DL_TIMER_CC1_OUTPUT);

    DL_TimerG_setCaptureCompareValue(
        PWM_MOTOR_INST, 0, DL_TIMER_CC_0_INDEX);
    DL_TimerG_setCaptureCompareValue(
        PWM_MOTOR_INST, 0, DL_TIMER_CC_1_INDEX);
}
