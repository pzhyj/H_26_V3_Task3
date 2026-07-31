/**
 * @file    mode_balance.c
 * @brief   M3 静态控球模式 — H题Task3: 静止状态下实现钢球平衡
 *
 * 【赛题要求】
 *   小车原地静止, 钢球置于摆杆中心点O:
 *     O → +5cm → 折返 → -5cm → 稳定在O
 *   时间 ≤5s
 *   精度 ±5cm处最大误差 ≤1cm
 *
 * 【实现方案】
 *   级联PID控制:
 *     K230摄像头 → 球位置(mm) → 位置环PID → 目标倾角 → 倾角环PID → 步进速度
 *     MPU6050     → 倾角(°)    → 倾角环PID → 步进速度
 *
 * 【状态机】
 *   S0_IDLE       → 等待启动 (短按KEY)
 *   S1_TO_P5      → 球移动到+50mm, 计时开始
 *   S2_TO_O       → 球折返到0mm
 *   S3_TO_M5      → 球移动到-50mm
 *   S4_TO_O_FINAL → 球折返到0mm, 稳定后计时停止
 *   S5_DONE       → 显示用时和最大误差, 等待按键
 *
 * 【LCD布局 (128×160)】
 *   第0行: "M3: BALL BALANCE"
 *   第2行: "Ball: +xx.x mm"
 *   第3行: "Angle: +x.xx deg"
 *   第4行: "Motor: +xxxxx sps"
 *   第5行: "Tgt: +xx mm"
 *   第6行: "State: xxxxxx"
 *   第8行: "Time: x.xx s"
 *   第9行: "MaxErr: xx.x mm"
 */

#include "mode_common.h"
#include "../BSP/stepper.h"
#include "../BSP/k230_vision.h"
#include "../Control/balance_controller.h"
#include <stdio.h>
#include <math.h>    /* fabsf */

/* ============================================================================
 *  模式状态枚举
 * ============================================================================ */

typedef enum {
    BAL_STATE_IDLE       = 0,   /**< 等待启动 */
    BAL_STATE_TO_P5      = 1,   /**< 移动到+50mm */
    BAL_STATE_TO_O       = 2,   /**< 折返到0mm */
    BAL_STATE_TO_M5      = 3,   /**< 移动到-50mm */
    BAL_STATE_TO_O_FINAL = 4,   /**< 最终稳定在0mm */
    BAL_STATE_DONE       = 5,   /**< 任务完成 */
} BalanceState;

/* ============================================================================
 *  模式私有数据
 * ============================================================================ */

static BalanceController g_balance;
static BalanceState      g_bal_state;
static uint32_t          g_bal_start_ms;    /**< 任务开始时间 */
static uint32_t          g_bal_elapsed_ms;  /**< 任务耗时 */
static float             g_bal_max_error;   /**< 最大位置误差(mm) */
static uint8_t           g_bal_done;        /**< 任务完成标志 */
static char              g_lcd_buf[32];     /**< LCD显示缓冲区 */

/* ============================================================================
 *  内部辅助函数
 * ============================================================================ */

/** 安全LCD显示 (带边界保护) */
static void lcd_safe_show(uint8_t row, const char *str, uint16_t fg, uint16_t bg)
{
    uint8_t y = row * 16;
    if (y > 144) y = 144;
    LCD_ShowString(0, y, (char *)str, fg, bg);
}

/** 更新最大误差 */
static void update_max_error(float ball_pos_mm)
{
    float err = g_balance.target_pos_mm - ball_pos_mm;
    float abs_err = (err >= 0) ? err : -err;
    if (abs_err > g_bal_max_error) {
        g_bal_max_error = abs_err;
    }
}

/** 执行状态切换 (带折返) */
static void transition_state(BalanceState new_state, float target_mm,
                              uint32_t current_ms)
{
    g_bal_state = new_state;
    Balance_SetTarget(&g_balance, target_mm);

    /* 记录开始时间 (S1_TO_P5时) */
    if (new_state == BAL_STATE_TO_P5) {
        g_bal_start_ms = current_ms;
        g_bal_max_error = 0.0f;
    }
}

/* ============================================================================
 *  模式接口实现
 * ============================================================================ */

static void bal_init(void)
{
    /* 步进电机使能 */
    Stepper_Enable();

    /* 初始化平衡控制器 */
    Balance_Init(&g_balance);
    Balance_Enable(&g_balance, 0);  /* 待用户按键启动 */

    /* 状态初始化 */
    g_bal_state       = BAL_STATE_IDLE;
    g_bal_done        = 0;
    g_bal_start_ms    = 0;
    g_bal_elapsed_ms  = 0;
    g_bal_max_error   = 0.0f;

    /* LCD欢迎画面 */
    LCD_Clear(WHITE);
    lcd_safe_show(0, "M3:BALL BALANCE  ", BLUE, WHITE);
    lcd_safe_show(2, "K230: Waiting... ", BLACK, WHITE);
    lcd_safe_show(3, "MPU:  Ready      ", BLACK, WHITE);
    lcd_safe_show(4, "Motor: Disabled  ", BLACK, WHITE);
    lcd_safe_show(6, "Hold position... ", BLACK, WHITE);
    lcd_safe_show(8, "Short:Start Stop ", GRAY, WHITE);
    lcd_safe_show(9, "Long:Next  Dbl:Esc", GRAY, WHITE);
}

static void bal_update(float dt)
{
    float ball_x;
    float pitch;
    uint8_t ball_valid;
    int32_t step_speed;
    uint32_t now_ms = g_sys_time_ms;

    /* 获取传感器数据 */
    ball_x     = K230_GetBallX();        /* mm */
    pitch      = g_pitch;               /* deg, MPU6050 */
    ball_valid = K230_IsBallDetected();
    (void)dt;  /* 使用固定10ms周期 */

    /* 轮询K230接收数据 */
    K230_Poll(now_ms);

    /* 根据状态执行控制 */
    switch (g_bal_state) {

    case BAL_STATE_IDLE:
        /* 等待用户按短键启动 */
        if (g_balance.enabled) {
            /* 用户已按启动 (由ModeMgr处理) */
            transition_state(BAL_STATE_TO_P5, 50.0f, now_ms);
        }
        /* 显示传感器数据 */
        snprintf(g_lcd_buf, 32, "Ball: %+6.1f mm %s", ball_x,
                 ball_valid ? "OK" : "LOST");
        lcd_safe_show(2, g_lcd_buf, BLACK, WHITE);
        snprintf(g_lcd_buf, 32, "Angle:%+6.2f deg  ", pitch);
        lcd_safe_show(3, g_lcd_buf, BLACK, WHITE);
        lcd_safe_show(6, "Press START     ", RED, WHITE);
        break;

    case BAL_STATE_TO_P5:
        /* 阶段1: O → +50mm */
        step_speed = Balance_Compute(&g_balance, ball_x, pitch, ball_valid, 0.01f);
        Stepper_SetSpeed(step_speed);
        update_max_error(ball_x);

        if (Balance_IsTargetReached(&g_balance)) {
            transition_state(BAL_STATE_TO_O, 0.0f, now_ms);
        }
        break;

    case BAL_STATE_TO_O:
        /* 阶段2: +50mm → 0mm (折返) */
        step_speed = Balance_Compute(&g_balance, ball_x, pitch, ball_valid, 0.01f);
        Stepper_SetSpeed(step_speed);
        update_max_error(ball_x);

        if (Balance_IsTargetReached(&g_balance)) {
            transition_state(BAL_STATE_TO_M5, -50.0f, now_ms);
        }
        break;

    case BAL_STATE_TO_M5:
        /* 阶段3: 0mm → -50mm */
        step_speed = Balance_Compute(&g_balance, ball_x, pitch, ball_valid, 0.01f);
        Stepper_SetSpeed(step_speed);
        update_max_error(ball_x);

        if (Balance_IsTargetReached(&g_balance)) {
            transition_state(BAL_STATE_TO_O_FINAL, 0.0f, now_ms);
        }
        break;

    case BAL_STATE_TO_O_FINAL:
        /* 阶段4: -50mm → 0mm (最终稳定) */
        step_speed = Balance_Compute(&g_balance, ball_x, pitch, ball_valid, 0.01f);
        Stepper_SetSpeed(step_speed);
        update_max_error(ball_x);

        if (Balance_IsTargetReached(&g_balance)) {
            /* 任务完成! */
            g_bal_elapsed_ms = now_ms - g_bal_start_ms;
            g_bal_state = BAL_STATE_DONE;
            g_bal_done  = 1;
            Balance_Enable(&g_balance, 0);   /* 停止控制 */
            Stepper_Stop();                    /* 电机停止 */
        }
        break;

    case BAL_STATE_DONE:
        /* 任务完成, 保持静止 */
        Stepper_SetSpeed(0);
        break;
    }

    /* ---- LCD更新 (统一显示) ---- */
    {
        const char *state_names[] = {
            "IDLE", "TO +5", "TO  0",
            "TO -5", "TO  0*", "DONE"
        };

        snprintf(g_lcd_buf, 32, "Ball: %+6.1f mm %s", ball_x,
                 ball_valid ? "OK" : "LOST");
        lcd_safe_show(2, g_lcd_buf, BLACK, WHITE);

        snprintf(g_lcd_buf, 32, "Angle:%+6.2f deg  ", pitch);
        lcd_safe_show(3, g_lcd_buf, BLACK, WHITE);

        snprintf(g_lcd_buf, 32, "Motor:%+6d sps ", (int)Stepper_GetSpeed());
        lcd_safe_show(4, g_lcd_buf, BLACK, WHITE);

        snprintf(g_lcd_buf, 32, "Tgt: %+5.0f mm     ",
                 g_balance.target_pos_mm);
        lcd_safe_show(5, g_lcd_buf, BLACK, WHITE);

        snprintf(g_lcd_buf, 32, "State: %s      ",
                 state_names[g_bal_state]);
        lcd_safe_show(6, g_lcd_buf,
            (g_bal_state == BAL_STATE_DONE) ? GREEN : BLUE, WHITE);

        /* 时间显示 */
        if (g_bal_state == BAL_STATE_DONE) {
            snprintf(g_lcd_buf, 32, "Time: %d.%02d s   ",
                (int)(g_bal_elapsed_ms / 1000),
                (int)((g_bal_elapsed_ms % 1000) / 10));
            lcd_safe_show(8, g_lcd_buf, RED, WHITE);

            snprintf(g_lcd_buf, 32, "MaxErr:%4.1f mm  ",
                     g_bal_max_error);
            lcd_safe_show(9, g_lcd_buf,
                (g_bal_max_error <= 10.0f) ? GREEN : RED, WHITE);
        } else if (g_bal_state != BAL_STATE_IDLE) {
            g_bal_elapsed_ms = now_ms - g_bal_start_ms;
            snprintf(g_lcd_buf, 32, "Time: %d.%02d s   ",
                (int)(g_bal_elapsed_ms / 1000),
                (int)((g_bal_elapsed_ms % 1000) / 10));
            lcd_safe_show(8, g_lcd_buf, BLACK, WHITE);

            snprintf(g_lcd_buf, 32, "MaxErr:%4.1f mm  ",
                     g_bal_max_error);
            lcd_safe_show(9, g_lcd_buf, BLACK, WHITE);
        }
    }
}

static uint8_t bal_is_done(void)
{
    return g_bal_done;
}

static void bal_stop(void)
{
    Balance_Enable(&g_balance, 0);
    Stepper_Stop();
    Stepper_Disable();
    g_bal_done  = 0;
    g_bal_state = BAL_STATE_IDLE;
}

/* ============================================================================
 *  模式接口导出
 * ============================================================================ */

const ModeInterface mode_balance = {
    .init    = bal_init,
    .update  = bal_update,
    .is_done = bal_is_done,
    .stop    = bal_stop,
    .name    = "M3:BALANCE",
};
