/**
 * @file    motor.c
 * @brief   MG310 电机 + TB6612FNG 双路电机驱动实现
 *
 * 【TB6612FNG 控制原理】
 *   TB6612 每个 H 桥由 4 个 MOSFET 组成（2个P沟道上管 + 2个N沟道下管）。
 *   通过 IN1/IN2 两个输入信号控制 4 个 MOSFET 的开关状态：
 *
 *   IN1=1, IN2=0, STBY=1:
 *     Q1(左上)导通, Q4(右下)导通, Q2(右上)截止, Q3(左下)截止
 *     电流方向: VM → Q1 → 电机(+) → 电机(-) → Q4 → GND
 *     效果: 电机正转
 *
 *   IN1=0, IN2=1, STBY=1:
 *     Q2(右上)导通, Q3(左下)导通, Q1(左上)截止, Q4(右下)截止
 *     电流方向: VM → Q2 → 电机(-) → 电机(+) → Q3 → GND
 *     效果: 电机反转
 *
 *   IN1=0, IN2=0 或 IN1=1, IN2=1:
 *     Q3+Q4(下管)导通 或 Q1+Q2(上管)导通
 *     电机两端短接在一起，旋转产生的反电动势被短路 → 快速刹车
 *     效果: 电机快速停止（比惯性滑行更快）
 *
 *   STBY=0:
 *     所有 MOSFET 关闭，H 桥输出高阻态
 *     效果: 电机惯性滑行（自由转动）
 *
 * 【PWM 调速原理】
 *   通过调节 PWM 占空比来控制电机的平均电压，从而控制转速。
 *   本项目使用 TIMA0 边沿对齐 PWM：
 *     计数器: 0→1→2→...→999→0→1→...（不断循环）
 *     CCP=0:   输出始终低电平 → 电机两端电压=0V → 停转
 *     CCP=500: 计数器 0~499 输出高, 500~999 输出低
 *             → 占空比 50% → 电机平均电压=VM×50%
 *     CCP=999: 计数器 0~998 输出高, 999 输出低
 *             → 占空比 99.9% → 电机接近全速
 *
 * 【JGB37-520 电机参数】
 *   额定电压: 12V (经 TB6612 VM 供电)
 *   减速比: 1:18.8
 *   编码器: 霍尔效应, 11 PPR (电机轴) × 18.8 减速比 = 207 PPR (输出轴)
 *          双边沿计数: 207 × 2 = 414 PPR
 *          每脉冲距离: 0.517mm (实测标定, 参见 encoder.h)
 */

#include "motor.h"
#include "delay.h"
#include <stdio.h>

/* ============================================================================
 * Motor B 方向反转说明:
 *   实测发现 Motor B (右轮) 的物理接线与 Motor A 相反。
 *   Motor A: IN1=1, IN2=0 → 正转(前进)
 *   Motor B: BIN1=0, BIN2=1 → 正转(前进) — 已反转适配
 *   代码通过交换 Motor B 的 BIN1/BIN2 控制逻辑来适配, 无需改接线。
 *   如果将来更换电机或重接线, 可在 Motor_Set_Speed 中恢复标准逻辑。
 * ============================================================================ */

/* ============================================================================
 *  Motor_Init() — 电机驱动初始化
 * ============================================================================
 * 初始化时确保所有控制信号处于安全状态：
 *   - STBY=0     (待机, H桥全部高阻)
 *   - IN1=IN2=0  (方向刹车)
 *   - PWM=0      (占空比 0%)
 * 这样即使 TB6612 的电机电源已经接通，电机也不会转动。
 */
void Motor_Init(void)
{
    /* 步骤1: 进入待机状态（STBY=0, H桥输出高阻） */
    STBY_OUT(0);

    /* 步骤2: 方向引脚全部拉低（IN1=IN2=0, 刹车配置） */
    AIN1_OUT(0);
    AIN2_OUT(0);
    BIN1_OUT(0);
    BIN2_OUT(0);

    /* 步骤3: PWM 占空比设为零
     * DL_TimerG_setCaptureCompareValue(TIMA0, 0, CCP_0) → PA8 输出常低
     * DL_TimerG_setCaptureCompareValue(TIMA0, 0, CCP_1) → PA9 输出常低 */
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, 0, PWM_MOTOR_CCP0_IDX);
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, 0, PWM_MOTOR_CCP1_IDX);
}

/* ============================================================================
 *  Motor_SelfTest() — 上电电机自检
 * ============================================================================
 * 在系统上电时短暂驱动两个电机，用于验证：
 *   1. TB6612 芯片供电正常（VCC 和 VM 均有电压）
 *   2. 电机接线正确（正方向符合预期）
 *   3. PWM 输出正常（示波器可测 PA8/PA9 有 4kHz 方波）
 *
 * 自检时序:
 *   t=0      STBY=1, Motor A 正转 (30% 占空比)
 *   t~300ms  Motor A 刹车, Motor B 正转 (30% 占空比)
 *   t~600ms  Motor B 刹车, STBY=0
 *
 * 注意: 现在 SysTick 在 SYSCFG_DL_init() 中已初始化,
 *       自检使用 delay_ms() 精确延时, 不再依赖 busy-wait。
 */
void Motor_SelfTest(void)
{
    uint32_t test_speed = 300;  /* 自检速度: 300/999 ≈ 30% 占空比 (安全低速) */

    /* ---- 阶段1: Motor A 正转约 500ms ---- */
    STBY_OUT(1);                                                  /* 使能 TB6612 */
    AIN1_OUT(1);                                                  /* AIN1=1, AIN2=0 → Motor A 正转 */
    AIN2_OUT(0);
    DL_TimerG_setCaptureCompareValue(
        PWM_MOTOR_INST, test_speed, PWM_MOTOR_CCP0_IDX);         /* PA8 PWM 占空比 = 300/999 */
    delay_ms(500);                                                /* 转动 500ms, 足够肉眼观察 */

    /* 停止 Motor A: 方向刹车 + PWM 清零 */
    AIN1_OUT(0);
    AIN2_OUT(0);
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, 0, PWM_MOTOR_CCP0_IDX);

    /* ---- 阶段2: Motor B 正转约 500ms ----
     * 注意: Motor B 方向已反转 (BIN1=0,BIN2=1=正转), 见文件头注释 */
    BIN1_OUT(0);                                                  /* BIN1=0, BIN2=1 → Motor B 正转 (已反转) */
    BIN2_OUT(1);
    DL_TimerG_setCaptureCompareValue(
        PWM_MOTOR_INST, test_speed, PWM_MOTOR_CCP1_IDX);         /* PA9 PWM 占空比 = 300/999 */
    delay_ms(500);                                                /* 转动 500ms, 足够肉眼观察 */

    /* 停止 Motor B: 方向刹车 + PWM 清零 */
    BIN1_OUT(0);
    BIN2_OUT(0);
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, 0, PWM_MOTOR_CCP1_IDX);

    /* 进入待机模式 */
    STBY_OUT(0);
}

/* ============================================================================
 *  Motor_Set_Speed() — 设置双电机速度和方向
 * ============================================================================
 * 这是电机控制的核心函数，支持：
 *   - 独立设置两路电机的速度（0~999）
 *   - 独立设置两路电机的方向（正转/反转）
 *   - 自动速度钳位（超出范围自动调整到最大值）
 *   - 自动待机管理（两路都停止时自动进入待机省电模式）
 *
 * TB6612 操作安全要点:
 *   1. 设置方向前确保 STBY=1（芯片处于工作模式）
 *   2. 先设置 IN1/IN2，再设置 PWM 占空比（避免短暂的不确定状态）
 *   3. 如果要切换方向，建议先刹车再反向（避免瞬间大电流）
 */
void Motor_Set_Speed(uint32_t speed_a, uint32_t speed_b,
                     uint8_t dir_a, uint8_t dir_b)
{
    /* 速度钳位保护 */
    if (speed_a > PWM_MAX) speed_a = PWM_MAX;
    if (speed_b > PWM_MAX) speed_b = PWM_MAX;

    /* ========== Motor A 控制 ========== */
    if (speed_a > 0) {
        STBY_OUT(1);                      /* 有电机需要运行 → 使能 TB6612 */
        if (dir_a == MOTOR_DIR_FWD) {     /* 正转: IN1=1, IN2=0 */
            AIN1_OUT(1);
            AIN2_OUT(0);
        } else {                          /* 反转: IN1=0, IN2=1 */
            AIN1_OUT(0);
            AIN2_OUT(1);
        }
    } else {
        /* 速度=0 → 短路刹车 (IN1=IN2=0) */
        AIN1_OUT(0);
        AIN2_OUT(0);
    }
    /* 写入 PWM 比较值 → TIMA0 硬件自动输出对应占空比的方波 */
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, speed_a, PWM_MOTOR_CCP0_IDX);

    /* ========== Motor B 控制 (方向已反转适配, 见文件头注释) ========== */
    /* 启动补偿: 右轮启动瞬间额外加 PWM, 抵消左轮响应快的瞬态左偏 */
    {
        static uint8_t  b_boost_cnt = 0;
        static uint32_t b_last_spd  = 0;

        if (speed_b > 0 && b_last_spd == 0) {
            b_boost_cnt = STARTUP_BOOST_CYCLES;   /* 检测到 0→启动, 开始补偿 */
        }
        b_last_spd = speed_b;

        if (b_boost_cnt > 0) {
            speed_b += MOTOR_B_STARTUP_BOOST;
            if (speed_b > PWM_MAX) speed_b = PWM_MAX;
            b_boost_cnt--;
        }
    }

    if (speed_b > 0) {
        STBY_OUT(1);
        if (dir_b == MOTOR_DIR_FWD) {
            BIN1_OUT(0);  /* 反转: FWD → BIN1=0, BIN2=1 */
            BIN2_OUT(1);
        } else {
            BIN1_OUT(1);  /* 反转: REV → BIN1=1, BIN2=0 */
            BIN2_OUT(0);
        }
    } else {
        BIN1_OUT(0);
        BIN2_OUT(0);
    }
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, speed_b, PWM_MOTOR_CCP1_IDX);

    /* 节能: 如果两路电机都停止了，自动进入待机模式
     * STBY=0 → TB6612 所有 H 桥输出高阻态，芯片进入微功耗模式 */
    if (speed_a == 0 && speed_b == 0) {
        STBY_OUT(0);
    }
}

/* ============================================================================
 *  Motor_Stop() — 紧急停止所有电机
 * ============================================================================
 * 停止顺序:
 *   1. PWM 占空比清零 (TIMA0 CCP0/CCP1 → 0)
 *   2. 方向引脚拉低 (IN1=IN2=0 → 短路刹车)
 *   3. STBY 拉低 (进入待机→高阻态/滑行)
 *
 * 实际上步骤2的刹车在步骤3后会被覆盖（STBY=0后H桥高阻）
 * 所以最终效果是 PWM 停止 + STBY待机 = 电机惯性滑行停止
 * 如果需要快速刹车，应保持 STBY=1 且 IN1=IN2=0
 */
void Motor_Stop(void)
{
    /* 步骤1: PWM 清零 */
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, 0, PWM_MOTOR_CCP0_IDX);
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, 0, PWM_MOTOR_CCP1_IDX);

    /* 步骤2: 方向刹车 */
    AIN1_OUT(0);
    AIN2_OUT(0);
    BIN1_OUT(0);
    BIN2_OUT(0);

    /* 步骤3: 待机模式 */
    STBY_OUT(0);
}

/* ============================================================================
 *  Key_Is_Pressed() — 按键状态读取
 * ============================================================================
 * PB21 按键：按键另一端接GND，无外部上拉，内部上拉 → 默认读到 1
 *            按键按下 → 接通GND → 读到 0 (低电平有效)
 *
 * 返回值: 0=松开, 1=按下
 * 注意: key.c 内部读取逻辑已做翻转 (按下=GND→读到0→翻转为1)，
 *       此函数直接调用 key.c 的 Key_IsPressed()。
 */
uint8_t Key_Is_Pressed(void)
{
    return KEY_READ();
}

/* ============================================================================
 *  Motor_BalanceTest() — 双轮同步测试
 * ============================================================================
 * 两轮给相同 PWM 跑 500ms，通过编码器脉冲比判断动力差异。
 * 在系统自检之后调用，LCD 显示 L/R 脉冲比。
 *
 * 用法: 看 LCD 上的比值
 *   L/R > 1.0 → 左轮强 → balance_l > 0 → 在 M1 中减左轮 PWM
 *   L/R < 1.0 → 右轮强 → balance_l < 0 → 在 M1 中减右轮 PWM
 */
void Motor_BalanceTest(uint32_t test_pwm, int16_t *balance_l)
{
    extern volatile int32_t g_enc_left_pulses;
    extern volatile int32_t g_enc_right_pulses;
    extern void LCD_ShowString(uint16_t x, uint16_t y,
        const char *str, uint16_t fg, uint16_t bg);

    char buf[32];
    int32_t start_l, start_r, end_l, end_r;

    /* 清零编码器 */
    __disable_irq();
    g_enc_left_pulses  = 0;
    g_enc_right_pulses = 0;
    __enable_irq();

    /* 两轮同步启动 */
    STBY_OUT(1);
    AIN1_OUT(1); AIN2_OUT(0);   /* 左轮正转 */
    BIN1_OUT(0); BIN2_OUT(1);   /* 右轮正转 (已反转适配) */
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, test_pwm, PWM_MOTOR_CCP0_IDX);
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, test_pwm, PWM_MOTOR_CCP1_IDX);

    /* 跑 500ms */
    for (volatile uint32_t i = 0; i < 5000000; i++) {}

    /* 快照编码器 */
    __disable_irq();
    end_l = g_enc_left_pulses;
    end_r = g_enc_right_pulses;
    g_enc_left_pulses  = 0;
    g_enc_right_pulses = 0;
    __enable_irq();

    /* 刹车 */
    AIN1_OUT(0); AIN2_OUT(0);
    BIN1_OUT(0); BIN2_OUT(0);
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, 0, PWM_MOTOR_CCP0_IDX);
    DL_TimerG_setCaptureCompareValue(PWM_MOTOR_INST, 0, PWM_MOTOR_CCP1_IDX);
    STBY_OUT(0);

    /* 算比值和建议补偿量 */
    float ratio = (end_r > 0) ? (float)end_l / (float)end_r : 1.0f;
    *balance_l = (int16_t)((ratio - 1.0f) * (float)test_pwm);

    /* LCD 显示 */
    LCD_ShowString(0, 112, "                    ", 0xFFFF, 0x0000);
    snprintf(buf, 32, "Bal: L%5d R%5d  ", (int)end_l, (int)end_r);
    LCD_ShowString(0, 112, buf, 0xFFFF, 0x0000);
    snprintf(buf, 32, "L/R=%.2f Bal=%4d ", ratio, (int)*balance_l);
    LCD_ShowString(0, 128, buf, 0xFFFF, 0x0000);

    /* 等用户看清 */
    for (volatile uint32_t i = 0; i < 10000000; i++) {}
}
