/**
 * @file    mode_back_forth.c
 * @brief   M8: 前进后退 — 前进100cm→停1s→后退100cm→停1s, 循环3次
 */

#include "mode_common.h"
#include "../Control/motion_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include <math.h>

#define BF_DIST_CM          100.0f
/** 前进速度 (cm/s) — 推荐范围 25~45 */
#define BF_FWD_SPEED         35.0f
/** 后退速度 (cm/s) — 比前进慢以确保稳定, 推荐范围 15~30 */
#define BF_REV_SPEED         25.0f
#define BF_WAIT_MS           1000
#define BF_CYCLES            3
#define BF_TIMEOUT_S         60.0f

typedef enum {
    STEP_FORWARD = 0,
    STEP_WAIT1,
    STEP_BACKWARD,
    STEP_WAIT2,
} BfStep;

static MotionController g_mc;
static uint8_t  g_cycle;         /* 0~2 */
static BfStep   g_step;
static float    g_elapsed_s;
static uint32_t g_wait_start_ms;
static uint8_t  g_cmd_started;

static void init(void)
{
    Motion_Init(&g_mc);
    Motion_ResetOdom(&g_mc, g_yaw);

    g_cycle        = 0;
    g_step         = STEP_FORWARD;
    g_elapsed_s    = 0.0f;
    g_cmd_started  = 0;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M8:FWD/BACK x3[▶]", BLACK, WHITE);
    LCD_ShowString(0, 16, "+100cm -100cm x3 ", BLACK, WHITE);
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

    if (g_cycle >= BF_CYCLES) { Motor_Stop(); return; }

    switch (g_step) {
    case STEP_FORWARD:
        if (!g_cmd_started) {
            Heading_Lock(&g_mc.heading, g_yaw);
            Motion_GoStraight(&g_mc, BF_DIST_CM, BF_FWD_SPEED);
            g_cmd_started = 1;
        }
        if (cmd_done) {
            g_step = STEP_WAIT1;
            g_wait_start_ms = g_sys_time_ms;
            g_cmd_started = 0;
        }
        break;

    case STEP_WAIT1:
        Motor_Stop();
        if (g_sys_time_ms - g_wait_start_ms > BF_WAIT_MS) {
            g_step = STEP_BACKWARD;
        }
        break;

    case STEP_BACKWARD:
        if (!g_cmd_started) {
            Heading_Lock(&g_mc.heading, g_yaw);
            Motion_GoStraight(&g_mc, -BF_DIST_CM, BF_REV_SPEED);
            g_cmd_started = 1;
        }
        if (cmd_done) {
            g_step = STEP_WAIT2;
            g_wait_start_ms = g_sys_time_ms;
            g_cmd_started = 0;
        }
        break;

    case STEP_WAIT2:
        Motor_Stop();
        if (g_sys_time_ms - g_wait_start_ms > BF_WAIT_MS) {
            g_cycle++;
            g_step = (g_cycle < BF_CYCLES) ? STEP_FORWARD : STEP_WAIT2;
        }
        break;
    }

    /* LCD */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        snprintf(buf, 32, "Cycle:%d/3 Step:%d   ", (int)g_cycle + 1, (int)g_step);
        LCD_ShowString(0, 32, buf, BLACK, WHITE);
        snprintf(buf, 32, "Dist:%.0f cm          ",
            g_mc.odom_dist_mm / 10.0f);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);
        snprintf(buf, 32, "PWM L:%3d R:%3d    ", (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    if (g_cycle >= BF_CYCLES) return 1;
    if (g_elapsed_s > BF_TIMEOUT_S) return 1;
    return 0;
}

static void stop(void)
{
    Motion_Stop(&g_mc);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
    LCD_ShowString(0, 112, "FWD/BACK STOPPED ", BLACK, WHITE);
}

const ModeInterface mode_back_forth = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M8:FWD/BACK",
};
