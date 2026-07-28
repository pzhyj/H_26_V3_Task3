/**
 * @file    motor.h
 * @brief   JGB37-520 编码电机 + TB6612FNG 双路电机驱动头文件（MSPM0G3507 天猛星开发板）
 *
 * 【TB6612FNG 简介】
 *   TB6612FNG 是东芝半导体生产的双路 H 桥电机驱动芯片，主要特性：
 *     - 双通道独立控制（可同时驱动两个直流电机）
 *     - 工作电压: VM=2.5~13.5V (电机电源), VCC=2.7~5.5V (逻辑电源)
 *     - 持续输出电流: 每通道 1.2A (峰值 3.2A)
 *     - 控制模式: IN1/IN2 方向 + PWM 调速
 *     - 待机模式: STBY=0 时所有 H 桥输出高阻态（电机可自由转动）
 *     - 内置过温保护和欠压锁定
 *
 * 【天猛星板电机引脚映射】
 *   信号名  MCU引脚   IOMUX        功能说明
 *   ------  -------   ------------  --------------------
 *   PWMA    PA8       PINCM19       Motor A 速度控制 (TIMA0 CCP0)
 *   PWMB    PA9       PINCM20       Motor B 速度控制 (TIMA0 CCP1)
 *   AIN1    PB4       PINCM17       Motor A 方向控制 IN1
 *   AIN2    PB5       PINCM18       Motor A 方向控制 IN2
 *   BIN1    PB6       PINCM23       Motor B 方向控制 IN1
 *   BIN2    PB7       PINCM24       Motor B 方向控制 IN2
 *   STBY    PA12      PINCM34       TB6612 待机控制 (0=待机, 1=工作)
 *   KEY     PB21      PINCM49       用户按键 (内部上拉, 按下=低电平)
 *
 * 【TB6612 控制真值表（单通道）】
 *   IN1  IN2  STBY  PWM   |  输出状态
 *   ───────────────────────┼─────────────────────
 *    0    0     x     x   |  短路刹车 (电机两端短接到GND)
 *    1    1     x     x   |  短路刹车 (电机两端短接到GND)
 *    1    0     1     P   |  正转 (CW), 速度 = PWM占空比
 *    0    1     1     P   |  反转 (CCW), 速度 = PWM占空比
 *    x    x     0     x   |  待机 (H桥高阻态, 电机惯性滑行)
 *
 * 【PWM 参数】
 *   定时器: TIMA0
 *   时钟:   BUSCLK/8 = 32MHz/8 = 4MHz
 *   周期:   1000 计数
 *   频率:   4MHz/1000 = 4kHz
 *   占空比: 0(=0%) ~ 999(=99.9%)
 */

#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "ti_msp_dl_config.h"

/* ============================================================================
 *  方向控制引脚操作宏（GPIO 读写简化封装）
 * ============================================================================
 * 所有宏都基于三元运算符实现: 输入非0→setPins(高电平), 输入0→clearPins(低电平)
 *
 * @note  这些宏直接引用 ti_msp_dl_config.h 中的引脚定义
 *        AIN1_OUT(1) → DL_GPIO_setPins(GPIOB, PIN_4) → PB4=HIGH
 *        AIN1_OUT(0) → DL_GPIO_clearPins(GPIOB, PIN_4) → PB4=LOW
 */

/* Motor A 方向控制 */
#define AIN1_OUT(x)  ((x) ? DL_GPIO_setPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN) \
                          : DL_GPIO_clearPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN))
#define AIN2_OUT(x)  ((x) ? DL_GPIO_setPins(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN) \
                          : DL_GPIO_clearPins(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN))

/* Motor B 方向控制 */
#define BIN1_OUT(x)  ((x) ? DL_GPIO_setPins(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN) \
                          : DL_GPIO_clearPins(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN))
#define BIN2_OUT(x)  ((x) ? DL_GPIO_setPins(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN) \
                          : DL_GPIO_clearPins(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN))

/* STBY 待机控制 (1=工作, 0=待机) */
#define STBY_OUT(x)  ((x) ? DL_GPIO_setPins(MOTOR_STBY_PORT, MOTOR_STBY_PIN) \
                          : DL_GPIO_clearPins(MOTOR_STBY_PORT, MOTOR_STBY_PIN))

/* 按键读取 (!! 规范化为 0 或 1) */
#define KEY_READ()   (!!(DL_GPIO_readPins(KEY_PORT, KEY_PIN)))

/* ============================================================================
 *  电机方向常量
 * ============================================================================
 * MOTOR_DIR_FWD (1) → Motor A: IN1=1, IN2=0 → 正转/前进方向
 *                      Motor B: BIN1=0, BIN2=1 → 正转/前进方向 (已反转)
 * MOTOR_DIR_REV (0) → Motor A: IN1=0, IN2=1 → 反转/后退方向
 *                      Motor B: BIN1=1, BIN2=0 → 反转/后退方向 (已反转)
 *
 * ⚠️ Motor B (右轮) 方向已反转适配:
 *   实测右轮物理接线方向与左轮相反, 代码在 motor.c 的 Motor_Set_Speed()
 *   中交换了 BIN1/BIN2 控制逻辑, 调用者无需关心此差异。
 *   如果更换电机或重接线后方向不对, 在 motor.c 中恢复标准逻辑即可。
 */
#define MOTOR_DIR_FWD   1   /* 正转 (Forward / Clockwise) */
#define MOTOR_DIR_REV   0   /* 反转 (Reverse / Counter-clockwise) */

/* ============================================================================
 *  PWM 占空比范围
 * ============================================================================
 * PWM_MAX = 999 → TIMA0 period = 1000, 所以最大比较值 = 999
 * 0        → 0% 占空比（电机停止）
 * 500      → 50% 占空比（中速）
 * 999      → 99.9% 占空比（接近全速）
 */
#define PWM_MAX     999

/* ---- 右轮启动补偿: 抵消左轮启动响应快的瞬态左偏 ---- */
#define MOTOR_B_STARTUP_BOOST   18      /* 右轮启动时额外 PWM 值 */
#define STARTUP_BOOST_CYCLES    3       /* 补偿持续周期 (3×10ms=30ms) */

/* ============================================================================
 *  驱动 API 函数声明
 * ============================================================================
 */

/**
 * @brief  电机驱动初始化
 * @note   将所有控制引脚拉低（刹车+待机状态），PWM 占空比清零
 *         调用后电机处于安全停止状态
 */
void Motor_Init(void);

/**
 * @brief  电机上电自检
 * @note   依次短时驱动两个电机正转，用于验证电机接线和驱动芯片是否正常:
 *           1. Motor A 正转约 300ms → 停止
 *           2. Motor B 正转约 300ms → 停止
 *           3. STBY 拉低（待机）
 *         自检速度 = 300/999 ≈ 30% 占空比（安全低速）
 *         使用 busy-wait 循环延时，不使用 SysTick（此时 SysTick 可能未初始化完毕）
 */
void Motor_SelfTest(void);

/**
 * @brief  双轮同步测试 — 两轮同PWM跑500ms, 通过编码器脉冲比判断动力差异
 * @param  test_pwm  测试用 PWM (0-999)
 * @param  balance_l  [out] 建议的左轮 PWM 平衡补偿量
 * @note   LCD 上显示 L/R 脉冲比, 比值>1→左轮强, <1→右轮强
 */
void Motor_BalanceTest(uint32_t test_pwm, int16_t *balance_l);

/**
 * @brief  设置双电机速度和方向
 * @param  speed_a  Motor A 速度 (0~PWM_MAX, 0=停止)
 * @param  speed_b  Motor B 速度 (0~PWM_MAX, 0=停止)
 * @param  dir_a    Motor A 方向 (MOTOR_DIR_FWD 或 MOTOR_DIR_REV)
 * @param  dir_b    Motor B 方向 (MOTOR_DIR_FWD 或 MOTOR_DIR_REV)
 * @note   超出范围的速度值会被自动钳位到 PWM_MAX
 *         当两路速度都为 0 时，自动进入待机模式以节省功耗
 */
void Motor_Set_Speed(uint32_t speed_a, uint32_t speed_b,
                     uint8_t dir_a, uint8_t dir_b);

/**
 * @brief  停止两个电机
 * @note   PWM 占空比清零 + 方向引脚拉低(刹车) + STBY 拉低(待机)
 *         等同于 Motor_Set_Speed(0, 0, 0, 0)
 */
void Motor_Stop(void);

/**
 * @brief  读取按键状态
 * @return 0=按键松开, 1=按键按下
 * @note   按键接GND，内部上拉使能，按下=低电平
 */
uint8_t Key_Is_Pressed(void);

#endif /* __MOTOR_H__ */
