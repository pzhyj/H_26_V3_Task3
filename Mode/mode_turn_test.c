/**
 * @file    mode_turn_test.c
 * @brief   M3: 原地转弯测试 — 90°/180°/360° 往返
 *
 * 序列: 左转90°→停1s→右转回→停3s→左转180°→停1s→右转回→停3s→左转360°→停1s→右转回
 * 目的: 验证陀螺仪角度环精度
 */

#include "mode_common.h"
#include "../Control/motion_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include <math.h>

/** 转弯速度 (cm/s) — 原地 pivot 旋转速度
 *  调大: 转弯更快; 调小: 更精确
 *  推荐范围: 8~18 */
#define TURN_SPEED          15.0f
#define WAIT_1S             1000
#define WAIT_3S             3000
#define TIMEOUT_S           120.0f

typedef enum {
    STEP_TURN_L90 = 0,
    STEP_WAIT1_1,
    STEP_TURN_R90,
    STEP_WAIT3_1,
    STEP_TURN_L180,
    STEP_WAIT1_2,
    STEP_TURN_R180,
    STEP_WAIT3_2,
    STEP_TURN_L360,
    STEP_WAIT1_3,
    STEP_TURN_R360,
    STEP_DONE,
} TurnStep;

static MotionController g_mc;
static TurnStep  g_step;
static float     g_elapsed_s;
static uint32_t  g_wait_start_ms;
static int16_t   g_step_count;

static void _StartTurn(float delta_deg)
{
    /* 锁定当前航向, 然后转 delta_deg */
    Heading_Lock(&g_mc.heading, g_yaw);
    Motion_TurnBy(&g_mc, delta_deg);
}

static void init(void)
{
    Motion_Init(&g_mc);
    Motion_ResetOdom(&g_mc, g_yaw);

    g_step       = STEP_TURN_L90;
    g_elapsed_s  = 0.0f;
    g_step_count = 0;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M3:TURN TEST [▶]", BLACK, WHITE);
    LCD_ShowString(0, 16, "90→180→360 loop", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;
    g_elapsed_s += dt;

    uint8_t cmd_done = Motion_Update(&g_mc, dt, g_yaw,
        g_enc_left_delta, g_enc_right_delta, &pwm_a, &pwm_b);

    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b,
            Motion_GetDirA(&g_mc), Motion_GetDirB(&g_mc));
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* 状态机 */
    switch (g_step) {
    case STEP_TURN_L90:
        if (g_step_count == 0) {
            _StartTurn(90.0f);
            g_step_count = 1;
        }
        if (cmd_done) { g_step = STEP_WAIT1_1; g_wait_start_ms = g_sys_time_ms; }
        break;

    case STEP_WAIT1_1:
        Motor_Stop();
        if (g_sys_time_ms - g_wait_start_ms > WAIT_1S)
            { g_step = STEP_TURN_R90; g_step_count = 0; }
        break;

    case STEP_TURN_R90:
        if (g_step_count == 0) { _StartTurn(-90.0f); g_step_count = 1; }
        if (cmd_done) { g_step = STEP_WAIT3_1; g_wait_start_ms = g_sys_time_ms; }
        break;

    case STEP_WAIT3_1:
        Motor_Stop();
        if (g_sys_time_ms - g_wait_start_ms > WAIT_3S)
            { g_step = STEP_TURN_L180; g_step_count = 0; }
        break;

    case STEP_TURN_L180:
        if (g_step_count == 0) { _StartTurn(180.0f); g_step_count = 1; }
        if (cmd_done) { g_step = STEP_WAIT1_2; g_wait_start_ms = g_sys_time_ms; }
        break;

    case STEP_WAIT1_2:
        Motor_Stop();
        if (g_sys_time_ms - g_wait_start_ms > WAIT_1S)
            { g_step = STEP_TURN_R180; g_step_count = 0; }
        break;

    case STEP_TURN_R180:
        if (g_step_count == 0) { _StartTurn(-180.0f); g_step_count = 1; }
        if (cmd_done) { g_step = STEP_WAIT3_2; g_wait_start_ms = g_sys_time_ms; }
        break;

    case STEP_WAIT3_2:
        Motor_Stop();
        if (g_sys_time_ms - g_wait_start_ms > WAIT_3S)
            { g_step = STEP_TURN_L360; g_step_count = 0; }
        break;

    case STEP_TURN_L360:
        if (g_step_count == 0) { _StartTurn(360.0f); g_step_count = 1; }
        if (cmd_done) { g_step = STEP_WAIT1_3; g_wait_start_ms = g_sys_time_ms; }
        break;

    case STEP_WAIT1_3:
        Motor_Stop();
        if (g_sys_time_ms - g_wait_start_ms > WAIT_1S)
            { g_step = STEP_TURN_R360; g_step_count = 0; }
        break;

    case STEP_TURN_R360:
        if (g_step_count == 0) { _StartTurn(-360.0f); g_step_count = 1; }
        if (cmd_done) { g_step = STEP_DONE; }
        break;

    case STEP_DONE:
        Motor_Stop();
        break;
    }

    /* LCD 刷新 */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        const char *names[] = {
            "L90","W1","R90","W3","L180","W1","R180","W3",
            "L360","W1","R360","DONE"
        };
        snprintf(buf, 32, "Step:%d %s       ", (int)g_step,
            (g_step <= STEP_DONE) ? names[g_step] : "?");
        LCD_ShowString(0, 32, buf, BLACK, WHITE);
        snprintf(buf, 32, "Yaw:%+6.1f deg    ", g_yaw);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);
        snprintf(buf, 32, "PWM L:%3d R:%3d   ", (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    if (g_step == STEP_DONE) return 1;
    if (g_elapsed_s > TIMEOUT_S) return 1;
    return 0;
}

static void stop(void)
{
    Motion_Stop(&g_mc);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
    LCD_ShowString(0, 112, "TURN TEST STOPPED", BLACK, WHITE);
}

const ModeInterface mode_turn_test = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M3:TURN TEST",
};
