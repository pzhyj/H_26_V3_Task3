/**
 * @file    stepper.c
 * @brief   MS42CG步进电机驱动实现 — TIMG6定时器中断 + 可变频率STEP脉冲
 *
 * 【工作原理】
 *   TIMG6配置为32位递减周期定时器, 每次归零产生中断。
 *   ISR中翻转STEP引脚 → 2次中断完成1个完整STEP脉冲周期。
 *   改变Timer周期即改变步进频率:
 *     step_rate (Hz) = BUSCLK / (2 × timer_period)
 *     timer_period    = BUSCLK / (2 × step_rate)
 *
 * 【方向控制】
 *   正转(CW):  DIR=高, step_speed > 0
 *   反转(CCW): DIR=低, step_speed < 0
 *
 * 【位置模式梯形加减速】
 *   ┌──────┐
 *   │ 匀加速 │ 加速度 = accel
 *   │ 匀速   │ 速度 = max_speed
 *   │ 匀减速 │ 减速度 = accel
 *   └──────┘
 *   减速点: 当剩余距离 = speed²/(2×accel) 时开始减速
 *
 * 【编码器反馈 (MS42CG内置编码器)】
 *   PA30 = A相 → GPIO双边沿中断 → 累加脉冲
 *   PB0  = B相 → 方向判断 (A相上升沿时B相电平)
 */

#include "stepper.h"
#include <stdlib.h>   /* abs */

/* ============================================================================
 *  全局状态
 * ============================================================================ */

static Stepper_State g_stepper;

/* ============================================================================
 *  内部辅助宏
 * ============================================================================ */

/** 设置DIR引脚电平 */
#define DIR_OUT(x)   ((x) ? DL_GPIO_setPins(STEPPER_DIR_PORT, STEPPER_DIR_PIN) \
                          : DL_GPIO_clearPins(STEPPER_DIR_PORT, STEPPER_DIR_PIN))

/** 翻转STEP引脚 (在ISR中调用, 尽量高效) */
#define STEP_TOGGLE() DL_GPIO_togglePins(STEPPER_STEP_PORT, STEPPER_STEP_PIN)

/** 计算定时器周期值 (BUSCLK=80MHz) */
static uint32_t calc_timer_period(int32_t speed)
{
    uint32_t abs_speed;
    uint32_t period;

    if (speed == 0) return STEPPER_TIMER_IDLE_PERIOD;

    abs_speed = (speed > 0) ? (uint32_t)speed : (uint32_t)(-speed);
    if (abs_speed < STEPPER_MIN_SPEED) abs_speed = STEPPER_MIN_SPEED;

    /* period = BUSCLK / (2 × speed) = 80,000,000 / (2 × speed) */
    period = 80000000UL / (2UL * abs_speed);

    /* 限制最小周期 (防止频率过高): 最低800 → 最大50kHz */
    if (period < 800) period = 800;

    /* 限制最大周期 (防止频率过低导致定时器溢出和响应迟钝) */
    if (period > STEPPER_TIMER_IDLE_PERIOD - 1)
        period = STEPPER_TIMER_IDLE_PERIOD - 1;

    return period;
}

/* ============================================================================
 *  位置模式 — 梯形加减速状态机
 * ============================================================================ */

/**
 * @brief  更新位置模式 — 计算当前周期应使用的速度
 * @note   每10ms主循环调用一次, 根据剩余距离动态调整速度
 */
static void Stepper_UpdatePosition(void)
{
    int32_t remaining;      /* 剩余步数 */
    int32_t abs_speed;
    int32_t decel_dist;     /* 减速所需距离 */

    if (g_stepper.mode != STEPPER_MODE_POS) return;

    remaining = g_stepper.target_steps - g_stepper.current_steps;

    /* 到达目标: 停止 */
    if (remaining == 0) {
        g_stepper.step_speed  = 0;
        g_stepper.in_position = 1;
        g_stepper.mode        = STEPPER_MODE_STOP;
        return;
    }

    /* 计算当前应该的速度 (符号 = 方向) */
    abs_speed  = (g_stepper.step_speed > 0) ? g_stepper.step_speed
                                            : -g_stepper.step_speed;
    decel_dist = (int32_t)(((int64_t)abs_speed * abs_speed)
                 / (2LL * (int64_t)g_stepper.accel));

    if (remaining > 0) {
        /* 正方向移动 */
        if (remaining <= decel_dist) {
            /* 减速阶段: 逐步降速 */
            abs_speed -= (int32_t)((int64_t)g_stepper.accel * 10 / 1000);  /* 10ms减量 */
            if (abs_speed < STEPPER_MIN_SPEED) abs_speed = STEPPER_MIN_SPEED;
        } else if (abs_speed < g_stepper.max_speed) {
            /* 加速阶段 */
            abs_speed += (int32_t)((int64_t)g_stepper.accel * 10 / 1000);
            if (abs_speed > g_stepper.max_speed) abs_speed = g_stepper.max_speed;
        }
        g_stepper.step_speed = abs_speed;
    } else {
        /* 负方向移动 */
        if ((-remaining) <= decel_dist) {
            abs_speed -= (int32_t)((int64_t)g_stepper.accel * 10 / 1000);
            if (abs_speed < STEPPER_MIN_SPEED) abs_speed = STEPPER_MIN_SPEED;
        } else if (abs_speed < g_stepper.max_speed) {
            abs_speed += (int32_t)((int64_t)g_stepper.accel * 10 / 1000);
            if (abs_speed > g_stepper.max_speed) abs_speed = g_stepper.max_speed;
        }
        g_stepper.step_speed = -abs_speed;
    }

    /* 更新DIR和定时器周期 */
    g_stepper.timer_period = calc_timer_period(g_stepper.step_speed);
}

/* ============================================================================
 *  TIMG6 中断服务程序
 * ============================================================================
 *
 * 每次定时器归零触发中断:
 *   1. 清除中断标志
 *   2. 翻转STEP引脚 (一个边沿 = 半个步进脉冲)
 *   3. 仅在上升沿时更新步数计数 (半周期后)
 *
 * ⚠️ ISR中只做最少量的操作: 翻转引脚 + 计数。
 *    速度/周期更新在Stepper_UpdatePosition()中完成(Main循环, 10ms)。
 */

/** 用于在ISR中区分上升/下降沿 */
static volatile uint8_t g_step_level = 0;

void STEPPER_TIMER_IRQHandler(void)
{
    /* 清除中断状态 */
    DL_TimerG_clearInterruptStatus(STEPPER_TIMER_INST, DL_TIMER_IIDX_ZERO);

    /* 翻转STEP引脚 */
    STEP_TOGGLE();
    g_step_level = !g_step_level;

    /* 仅在上升沿时更新位置计数 (一个完整脉冲 = 1步) */
    if (g_step_level) {
        if (g_stepper.step_speed > 0) {
            g_stepper.current_steps++;
        } else if (g_stepper.step_speed < 0) {
            g_stepper.current_steps--;
        }
    }
}

/* ============================================================================
 *  API 实现
 * ============================================================================ */

/**
 * @brief  步进电机驱动初始化
 */
void Stepper_Init(void)
{
    DL_TimerG_ClockConfig clock_cfg;
    DL_TimerG_TimerConfig timer_cfg;

    /* ---- 初始化状态结构体 ---- */
    g_stepper.mode         = STEPPER_MODE_STOP;
    g_stepper.current_steps = 0;
    g_stepper.target_steps  = 0;
    g_stepper.step_speed    = 0;
    g_stepper.target_speed  = 0;
    g_stepper.dir           = STEPPER_DIR_CW;
    g_stepper.accel         = STEPPER_DEFAULT_ACCEL;
    g_stepper.max_speed     = STEPPER_MAX_SPEED;
    g_stepper.decel_start   = 0;
    g_stepper.timer_period  = STEPPER_TIMER_IDLE_PERIOD;
    g_stepper.enc_pulses    = 0;
    g_stepper.enabled       = 0;
    g_stepper.in_position   = 0;
    g_step_level            = 0;

    /* ---- TIMG6定时器配置 ----
     * 时钟: BUSCLK=80MHz, 分频=1
     * 模式: 周期递减, 初始周期=IDLE(不产生有效脉冲)
     * 不启动: startTimer = DL_TIMER_STOP (等待首次速度设置后启动) */
    clock_cfg.clockSel    = DL_TIMER_CLOCK_BUSCLK;
    clock_cfg.divideRatio = DL_TIMER_CLOCK_DIVIDE_1;
    DL_TimerG_setClockConfig(STEPPER_TIMER_INST, &clock_cfg);

    timer_cfg.period      = STEPPER_TIMER_IDLE_PERIOD;
    timer_cfg.startTimer  = DL_TIMER_STOP;
    DL_TimerG_initTimerMode(STEPPER_TIMER_INST, &timer_cfg);

    /* 使能归零中断 (Zero Interrupt) */
    DL_TimerG_enableInterrupt(STEPPER_TIMER_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);
    DL_TimerG_clearInterruptStatus(STEPPER_TIMER_INST, DL_TIMER_IIDX_ZERO);

    /* NVIC: TIMG6中断使能, 优先级=3 (低于编码器/MPU6050, 高于UART) */
    NVIC_SetPriority(STEPPER_TIMER_INT_IRQN, 3);
    NVIC_EnableIRQ(STEPPER_TIMER_INT_IRQN);
}

/**
 * @brief  使能步进电机
 */
void Stepper_Enable(void)
{
    DL_GPIO_clearPins(STEPPER_EN_PORT, STEPPER_EN_PIN);  /* EN低=使能 */
    g_stepper.enabled = 1;
}

/**
 * @brief  禁用步进电机
 */
void Stepper_Disable(void)
{
    Stepper_Stop();  /* 先停脉冲 */
    DL_GPIO_setPins(STEPPER_EN_PORT, STEPPER_EN_PIN);    /* EN高=禁用 */
    g_stepper.enabled = 0;
}

/**
 * @brief  设置步进速度 (速度模式)
 */
void Stepper_SetSpeed(int32_t speed)
{
    /* 钳位速度 */
    if (speed > STEPPER_MAX_SPEED)  speed = STEPPER_MAX_SPEED;
    if (speed < -STEPPER_MAX_SPEED) speed = -STEPPER_MAX_SPEED;

    g_stepper.mode        = STEPPER_MODE_SPEED;
    g_stepper.target_speed = speed;
    g_stepper.step_speed   = speed;
    g_stepper.in_position  = 0;

    if (speed == 0 || (speed > 0 ? speed : -speed) < STEPPER_MIN_SPEED) {
        /* 停止 */
        g_stepper.step_speed   = 0;
        g_stepper.timer_period = STEPPER_TIMER_IDLE_PERIOD;
        DL_Timer_stopCounter(STEPPER_TIMER_INST);
    } else {
        /* 设置方向 */
        if (speed > 0) {
            g_stepper.dir = STEPPER_DIR_CW;
            DIR_OUT(1);
        } else {
            g_stepper.dir = STEPPER_DIR_CCW;
            DIR_OUT(0);
        }

        /* 计算定时器周期并启动 */
        g_stepper.timer_period = calc_timer_period(speed);
        DL_Timer_setLoadValue(STEPPER_TIMER_INST, g_stepper.timer_period);
        DL_Timer_startCounter(STEPPER_TIMER_INST);
    }
}

/**
 * @brief  设置目标位置 (位置模式)
 */
void Stepper_MoveTo(int32_t target, int32_t speed, int32_t accel)
{
    /* 钳位目标位置到机械限位 */
    if (target > STEPPER_MAX_STEPS)  target = STEPPER_MAX_STEPS;
    if (target < STEPPER_MIN_STEPS)  target = STEPPER_MIN_STEPS;

    /* 钳位速度 */
    if (speed > STEPPER_MAX_SPEED) speed = STEPPER_MAX_SPEED;
    if (speed < STEPPER_MIN_SPEED) speed = STEPPER_MIN_SPEED;

    g_stepper.mode         = STEPPER_MODE_POS;
    g_stepper.target_steps  = target;
    g_stepper.max_speed     = speed;
    g_stepper.accel         = accel;
    g_stepper.in_position   = 0;
    g_stepper.decel_start   = 0;

    /* 初始速度: 从0开始加速 */
    g_stepper.step_speed = (target > g_stepper.current_steps)
                           ? STEPPER_MIN_SPEED : -STEPPER_MIN_SPEED;

    /* 设置方向 */
    if (g_stepper.step_speed > 0) {
        g_stepper.dir = STEPPER_DIR_CW;
        DIR_OUT(1);
    } else {
        g_stepper.dir = STEPPER_DIR_CCW;
        DIR_OUT(0);
    }

    /* 启动定时器 */
    g_stepper.timer_period = calc_timer_period(STEPPER_MIN_SPEED);
    DL_Timer_setLoadValue(STEPPER_TIMER_INST, g_stepper.timer_period);
    DL_Timer_startCounter(STEPPER_TIMER_INST);
}

/**
 * @brief  急停 — 停止脉冲但保持锁定
 */
void Stepper_Stop(void)
{
    DL_Timer_stopCounter(STEPPER_TIMER_INST);
    g_stepper.step_speed   = 0;
    g_stepper.target_speed  = 0;
    g_stepper.timer_period  = STEPPER_TIMER_IDLE_PERIOD;
    g_stepper.mode          = STEPPER_MODE_STOP;
    g_stepper.in_position   = 1;
    DL_GPIO_clearPins(STEPPER_STEP_PORT, STEPPER_STEP_PIN);  /* STEP拉低 */
}

/**
 * @brief  紧急释放
 */
void Stepper_EmergencyRelease(void)
{
    Stepper_Stop();
    DL_GPIO_setPins(STEPPER_EN_PORT, STEPPER_EN_PIN);        /* EN高=禁用 */
    g_stepper.enabled = 0;
}

/**
 * @brief  位置模式是否完成
 */
uint8_t Stepper_IsDone(void)
{
    return g_stepper.in_position;
}

/**
 * @brief  获取当前步数
 */
int32_t Stepper_GetPosition(void)
{
    return g_stepper.current_steps;
}

/**
 * @brief  归零
 */
void Stepper_SetZero(void)
{
    g_stepper.current_steps = 0;
    g_stepper.target_steps  = 0;
}

/**
 * @brief  使能状态
 */
uint8_t Stepper_IsEnabled(void)
{
    return g_stepper.enabled;
}

/**
 * @brief  获取当前步进速度
 */
int32_t Stepper_GetSpeed(void)
{
    return g_stepper.step_speed;
}

/* ============================================================================
 *  主循环更新函数 (由 main.c 每 10ms 调用)
 * ============================================================================ */

/**
 * @brief  步进电机状态更新 — 位置模式加减速规划
 * @note   每个主循环周期(10ms)调用一次
 *         在位置模式下动态调整速度实现梯形加减速
 */
void Stepper_Update(uint32_t dt_ms)
{
    (void)dt_ms;  /* 当前使用固定10ms周期 */

    if (g_stepper.mode != STEPPER_MODE_POS) return;
    if (g_stepper.in_position) return;

    /* 更新位置模式加减速 */
    Stepper_UpdatePosition();

    /* 更新定时器周期 */
    DL_Timer_setLoadValue(STEPPER_TIMER_INST, g_stepper.timer_period);
}
