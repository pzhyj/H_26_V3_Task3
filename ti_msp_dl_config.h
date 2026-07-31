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
 *     - CPU 时钟频率 (80MHz, SYSOSC+PLL)
 *     - 引脚组的端口和引脚位定义
 *     - 外设实例选择 (I2C0, UART0, TIMA0, SPI1)
 *     - 模块初始化函数声明
 *
 * 【硬件模块列表】
 *   - LEDB     : PB22, 板载用户LED
 *   - GrayS    : PA14-17, 八路灰度传感器 (3-bit MUX + OUT)
 *   - PWM_MOTOR: PA8/PA9, TIMA0双通道PWM (电机调速)
 *   - Motor Dir: PB4-7, TB6612方向控制
 *   - STBY     : PA12, TB6612待机控制
 *   - KEY      : PB21, 用户按键 (外部下拉)
 *   - I2C_0    : PA0/PA1, MPU6050陀螺仪 (400kHz)
 *   - MPU6050  : PA7, DMP数据就绪中断 (下降沿)
 *   - UART_0   : PA10/PA11, 调试串口 (115200)
 *   - Encoder  : PA26/PA27/PA28/PA31, MG310霍尔编码器
 *   - LCD_SPI  : PB8/9/10/11/14/26, ST7735S TFT (SPI1)
 */

#ifndef ti_msp_dl_config_h
#define ti_msp_dl_config_h

/* ============================================================================
 *  芯片型号宏定义
 * ============================================================================ */
#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

/* ============================================================================
 *  跨编译器弱符号宏定义
 * ============================================================================ */
#if defined(__ti_version__) || defined(__TI_COMPILER_VERSION__)
#define SYSCONFIG_WEAK __attribute__((weak))
#elif defined(__IAR_SYSTEMS_ICC__)
#define SYSCONFIG_WEAK __weak
#elif defined(__GNUC__)
#define SYSCONFIG_WEAK __attribute__((weak))
#endif

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#ifdef __cplusplus
extern "C" {
#endif

/* clang-format off */

/* ============================================================================
 *  系统参数定义
 * ============================================================================ */

/**
 * @brief 上电稳定延迟周期数
 */
#define POWER_STARTUP_DELAY                                                (16)

/**
 * @brief CPU 主时钟频率 = 80,000,000 (80MHz)
 *
 * 时钟路径: SYSOSC(32MHz) → PLL(qDiv=4,pDiv=2) → CLK2X=80MHz → MCLK/BUSCLK
 * 与参考工程 runstraight_real 完全一致
 */
#define CPUCLK_FREQ                                                     80000000

/* ============================================================================
 *  I2C_0 — MPU6050 陀螺仪 (I2C0, 400kHz Fast Mode)
 * ============================================================================ */
#define I2C_0_INST                                                          I2C0
#define I2C_0_INST_IRQHandler                                    I2C0_IRQHandler
#define I2C_0_INST_INT_IRQN                                        I2C0_INT_IRQn
#define I2C_0_BUS_SPEED_HZ                                                400000
#define GPIO_I2C_0_SDA_PORT                                                GPIOA
#define GPIO_I2C_0_SDA_PIN                                        DL_GPIO_PIN_10
#define GPIO_I2C_0_IOMUX_SDA                                     (IOMUX_PINCM21)
#define GPIO_I2C_0_IOMUX_SDA_FUNC                      IOMUX_PINCM21_PF_I2C0_SDA
#define GPIO_I2C_0_SCL_PORT                                                GPIOA
#define GPIO_I2C_0_SCL_PIN                                        DL_GPIO_PIN_11
#define GPIO_I2C_0_IOMUX_SCL                                     (IOMUX_PINCM22)
#define GPIO_I2C_0_IOMUX_SCL_FUNC                      IOMUX_PINCM22_PF_I2C0_SCL

/* ============================================================================
 *  UART_0 — 调试串口 (UART0, 115200 baud, 8N1)
 * ============================================================================ */
#define UART_0_INST                                                        UART0
#define UART_0_INST_FREQUENCY                                           40000000
#define UART_0_INST_IRQHandler                                  UART0_IRQHandler
#define UART_0_INST_INT_IRQN                                      UART0_INT_IRQn
#define GPIO_UART_0_RX_PORT                                                GPIOA
#define GPIO_UART_0_TX_PORT                                                GPIOA
#define GPIO_UART_0_RX_PIN                                        DL_GPIO_PIN_11
#define GPIO_UART_0_TX_PIN                                        DL_GPIO_PIN_10
#define GPIO_UART_0_IOMUX_RX                                     (IOMUX_PINCM22)
#define GPIO_UART_0_IOMUX_TX                                     (IOMUX_PINCM21)
#define GPIO_UART_0_IOMUX_RX_FUNC                      IOMUX_PINCM22_PF_UART0_RX
#define GPIO_UART_0_IOMUX_TX_FUNC                      IOMUX_PINCM21_PF_UART0_TX
#define UART_0_BAUD_RATE                                                (115200)
#define UART_0_IBRD_40_MHZ_115200_BAUD                                      (21)
#define UART_0_FBRD_40_MHZ_115200_BAUD                                      (45)

/* ============================================================================
 *  LEDB — 板载用户 LED (PB22, 低电平点亮)
 * ============================================================================ */
#define LEDB_PORT                                                        (GPIOB)
#define LEDB_PIN_22_PIN                                         (DL_GPIO_PIN_22)
#define LEDB_PIN_22_IOMUX                                        (IOMUX_PINCM50)

/* ============================================================================
 *  MPU6050 — 陀螺仪中断引脚 (PA27, 下降沿触发, 共享GROUP1)
 * ============================================================================ */
#define MPU6050_PORT                                                     (GPIOA)
/* PA27 使用的中断资源 */
#define MPU6050_INT_IRQN                                        (GPIOA_INT_IRQn)
#define MPU6050_INT_IIDX                        (DL_INTERRUPT_GROUP1_IIDX_GPIOA)
#define MPU6050_INT_PIN_IIDX                                (DL_GPIO_IIDX_DIO27)
#define MPU6050_INT_PIN_PIN                                     (DL_GPIO_PIN_27)
#define MPU6050_INT_PIN_IOMUX                                   (IOMUX_PINCM60)

/* ============================================================================
 *  GrayS — 八路灰度传感器 (PA14-17, 3-bit MUX + OUT)
 * ============================================================================
 * 通道选择: AD0(PA14)=bit0, AD1(PA15)=bit1, AD2(PA16)=bit2
 * 数据输入: OUT(PA17), 0=白(反射)/1=黑(吸收)
 */
#define GrayS_PORT                                                       (GPIOA)

#define GrayS_PIN_0_PIN                                         (DL_GPIO_PIN_14)
#define GrayS_PIN_0_IOMUX                                        (IOMUX_PINCM36)
#define GrayS_PIN_1_PIN                                         (DL_GPIO_PIN_15)
#define GrayS_PIN_1_IOMUX                                        (IOMUX_PINCM37)
#define GrayS_PIN_2_PIN                                         (DL_GPIO_PIN_16)
#define GrayS_PIN_2_IOMUX                                        (IOMUX_PINCM38)
#define GrayS_PIN_3_PIN                                         (DL_GPIO_PIN_17)
#define GrayS_PIN_3_IOMUX                                        (IOMUX_PINCM39)

/* ============================================================================
 *  PWM_MOTOR — 电机 PWM (TIMA0, 双通道)
 * ============================================================================
 * 时钟: BUSCLK/8 = 4MHz (@32MHz BUSCLK)
 * 周期: 1000 → PWM频率 = 4MHz/1000 = 4kHz
 * 占空比: 0-999
 */
#define PWM_MOTOR_INST                                                   TIMA0
#define PWM_MOTOR_CCP0_IDX                          (DL_TIMER_CC_0_INDEX)
#define PWM_MOTOR_CCP1_IDX                          (DL_TIMER_CC_1_INDEX)

#define PWM_MOTOR_A_IOMUX                                      IOMUX_PINCM19
#define PWM_MOTOR_A_FUNC                        IOMUX_PINCM19_PF_TIMA0_CCP0
#define PWM_MOTOR_B_IOMUX                                      IOMUX_PINCM20
#define PWM_MOTOR_B_FUNC                        IOMUX_PINCM20_PF_TIMA0_CCP1

/* ============================================================================
 *  TB6612 方向控制引脚 (PB4-7) + 待机 (PA12)
 * ============================================================================ */
#define MOTOR_AIN1_PORT                                                  GPIOB
#define MOTOR_AIN1_PIN                                           DL_GPIO_PIN_4
#define MOTOR_AIN1_IOMUX                                        IOMUX_PINCM17

#define MOTOR_AIN2_PORT                                                  GPIOB
#define MOTOR_AIN2_PIN                                           DL_GPIO_PIN_5
#define MOTOR_AIN2_IOMUX                                        IOMUX_PINCM18

#define MOTOR_BIN1_PORT                                                  GPIOB
#define MOTOR_BIN1_PIN                                           DL_GPIO_PIN_6
#define MOTOR_BIN1_IOMUX                                        IOMUX_PINCM23

#define MOTOR_BIN2_PORT                                                  GPIOB
#define MOTOR_BIN2_PIN                                           DL_GPIO_PIN_7
#define MOTOR_BIN2_IOMUX                                        IOMUX_PINCM24

#define MOTOR_STBY_PORT                                                  GPIOA
#define MOTOR_STBY_PIN                                          DL_GPIO_PIN_12
#define MOTOR_STBY_IOMUX                                        IOMUX_PINCM34

/* ============================================================================
 *  KEY — 用户按键 (PB21, 外部下拉, 按下=高电平)
 * ============================================================================ */
#define KEY_PORT                                                         GPIOB
#define KEY_PIN                                                   DL_GPIO_PIN_21
#define KEY_IOMUX                                                IOMUX_PINCM49

/* ============================================================================
 *  ENCODER — MG310 霍尔编码器
 * ============================================================================
 * Motor A (左轮): A相=PA25(脉冲中断), B相=PA31(方向检测)
 * Motor B (右轮): A相=PA26(脉冲中断), B相=PA28(方向检测)
 * 注: A相使用双边沿中断, B相仅读取电平
 */
#define ENCODER_A_PORT                                                   GPIOA
#define ENCODER_A_PIN                                            DL_GPIO_PIN_25
#define ENCODER_A_IOMUX                                          IOMUX_PINCM55

#define ENCODER_B_PORT                                                   GPIOA
#define ENCODER_B_PIN                                            DL_GPIO_PIN_26
#define ENCODER_B_IOMUX                                         IOMUX_PINCM59

/* 方向检测引脚 (B相, 仅读取) */
#define ENCODER_A_DIR_PORT                                               GPIOA
#define ENCODER_A_DIR_PIN                                        DL_GPIO_PIN_31
#define ENCODER_A_DIR_IOMUX                                      IOMUX_PINCM6

#define ENCODER_B_DIR_PORT                                               GPIOA
#define ENCODER_B_DIR_PIN                                        DL_GPIO_PIN_28
#define ENCODER_B_DIR_IOMUX                                      IOMUX_PINCM3

/* 双边沿中断极性 (用于 DL_GPIO_setUpperPinsPolarity) */
#define ENCODER_A_PIN_EDGE                           DL_GPIO_PIN_25_EDGE_RISE_FALL
#define ENCODER_B_PIN_EDGE                           DL_GPIO_PIN_26_EDGE_RISE_FALL

/* ============================================================================
 *  UART_2 — K230视觉模块通信串口 (UART2, 921600 baud, 8N1)
 * ============================================================================
 * K230 TX → PA22(UART2 RX), K230 RX ← PA21(UART2 TX)
 * 高波特率降低视觉数据传输延迟, 提高控球响应速度
 */
#define UART_2_INST                                                        UART2
#define UART_2_INST_FREQUENCY                                           40000000
#define UART_2_INST_IRQHandler                                  UART2_IRQHandler
#define UART_2_INST_INT_IRQN                                      UART2_INT_IRQn
#define GPIO_UART_2_RX_PORT                                                GPIOA
#define GPIO_UART_2_TX_PORT                                                GPIOA
#define GPIO_UART_2_RX_PIN                                        DL_GPIO_PIN_22
#define GPIO_UART_2_TX_PIN                                        DL_GPIO_PIN_21
#define GPIO_UART_2_IOMUX_RX                                     (IOMUX_PINCM44)
#define GPIO_UART_2_IOMUX_TX                                     (IOMUX_PINCM43)
#define GPIO_UART_2_IOMUX_RX_FUNC                      IOMUX_PINCM44_PF_UART2_RX
#define GPIO_UART_2_IOMUX_TX_FUNC                      IOMUX_PINCM43_PF_UART2_TX
#define UART_2_BAUD_RATE                                                (921600)
#define UART_2_IBRD_40_MHZ_921600_BAUD                                       (2)
#define UART_2_FBRD_40_MHZ_921600_BAUD                                      (46)

/* ============================================================================
 *  STEPPER — MS42CG步进电机控制 (TIMG6定时器中断 + GPIO)
 * ============================================================================
 * STEP1: PA29(PINCM4) — TIMG6 ISR中翻转, 接D36A STEP+
 * DIR1:  PB15(PINCM32) — 方向控制, 接D36A DIR+
 * EN1:   PB16(PINCM33) — 使能控制(低有效), 接D36A EN+
 * TIMG6: 32位通用定时器, 可变周期中断产生STEP脉冲序列
 */
#define STEPPER_STEP_PORT                                                GPIOA
#define STEPPER_STEP_PIN                                         DL_GPIO_PIN_29
#define STEPPER_STEP_IOMUX                                       IOMUX_PINCM4

#define STEPPER_DIR_PORT                                                 GPIOB
#define STEPPER_DIR_PIN                                          DL_GPIO_PIN_15
#define STEPPER_DIR_IOMUX                                       IOMUX_PINCM32

#define STEPPER_EN_PORT                                                  GPIOB
#define STEPPER_EN_PIN                                           DL_GPIO_PIN_16
#define STEPPER_EN_IOMUX                                        IOMUX_PINCM33

#define STEPPER_TIMER_INST                                               TIMG6
#define STEPPER_TIMER_IRQHandler                                TIMG6_IRQHandler
#define STEPPER_TIMER_INT_IRQN                                    TIMG6_INT_IRQn

/* ============================================================================
 *  STEPPER_ENCODER — MS42CG步进电机编码器 (可选, 闭环反馈)
 * ============================================================================
 * ENC_A: PA30(PINCM5) — A相脉冲, GPIO双边沿中断计数
 * ENC_B: PB0(PINCM12) — B相方向判断, GPIO只读
 */
#define STEPPER_ENC_A_PORT                                               GPIOA
#define STEPPER_ENC_A_PIN                                        DL_GPIO_PIN_30
#define STEPPER_ENC_A_IOMUX                                      IOMUX_PINCM5

#define STEPPER_ENC_B_PORT                                               GPIOB
#define STEPPER_ENC_B_PIN                                         DL_GPIO_PIN_0
#define STEPPER_ENC_B_IOMUX                                     IOMUX_PINCM12

/* clang-format on */

/* ============================================================================
 *  初始化函数声明
 * ============================================================================ */
void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);
void SYSCFG_DL_I2C_0_init(void);
void SYSCFG_DL_UART_0_init(void);
void SYSCFG_DL_UART_2_init(void);
void SYSCFG_DL_SYSTICK_init(void);
void SYSCFG_DL_PWM_MOTOR_init(void);

bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
