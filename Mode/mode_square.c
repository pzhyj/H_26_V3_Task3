/**
 * @file    mode_square.c
 * @brief   M4: 正方形轨迹 — 前进100cm + 左转90°, 循环3圈
 *
 * 控制: GoStraight(100cm, 30cm/s) → TurnBy(+90°) × 12 段
 *       最后 20cm 线性减速, 转弯完立即衔接下一段
 */

#include "mode_common.h"
#include "../Control/motion_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include <math.h>

#define SQUARE_SIDE_CM      100.0f
/** 直行速度 (cm/s) — 正方形每边的巡航速度
 *  调大: 跑更快; 调小: 更精确的转弯衔接
 *  推荐范围: 25~50 */
#define SQUARE_SPEED        40.0f
#define SQUARE_TURN_DEG     90.0f
#define SQUARE_TOTAL_SEG    12      /* 3圈 × 4边 */
#define SQUARE_TIMEOUT_S    120.0f

typedef enum {
    STEP_FORWARD = 0,
    STEP_TURN,
} SegStep;

static MotionController g_mc;
static uint8_t  g_seg_index;       /* 当前段号 0~11 */
static SegStep  g_seg_step;        /* 每段内: 前进→转弯 */
static float    g_elapsed_s;
static uint8_t  g_cmd_started;

static void init(void)
{
    Motion_Init(&g_mc);
    Motion_ResetOdom(&g_mc, g_yaw);

    g_seg_index   = 0;
    g_seg_step    = STEP_FORWARD;
    g_elapsed_s   = 0.0f;
    g_cmd_started = 0;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M4:SQUARE 3LAPS[▶]", BLACK, WHITE);
    LCD_ShowString(0, 16, "100cm x4 x3 laps", BLACK, WHITE);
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
    if (g_seg_index >= SQUARE_TOTAL_SEG) {
        Motor_Stop();
        return;
    }

    switch (g_seg_step) {
    case STEP_FORWARD:
        if (!g_cmd_started) {
            /* 锁定航向后直行 */
            Heading_Lock(&g_mc.heading, g_yaw);
            Motion_GoStraight(&g_mc, SQUARE_SIDE_CM, SQUARE_SPEED);
            g_cmd_started = 1;
        }
        if (cmd_done) {
            g_seg_step    = STEP_TURN;
            g_cmd_started = 0;
        }
        break;

    case STEP_TURN:
        if (!g_cmd_started) {
            Heading_Lock(&g_mc.heading, g_yaw);
            Motion_TurnBy(&g_mc, SQUARE_TURN_DEG);
            g_cmd_started = 1;
        }
        if (cmd_done) {
            g_seg_index++;
            g_seg_step    = STEP_FORWARD;
            g_cmd_started = 0;
        }
        break;
    }

    /* LCD 刷新 */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        int lap  = g_seg_index / 4 + 1;
        int side = g_seg_index % 4 + 1;
        snprintf(buf, 32, "Lap:%d/3 Side:%d/4  ", lap, side);
        LCD_ShowString(0, 32, buf, BLACK, WHITE);
        snprintf(buf, 32, "Step:%s seg:%d/12",
            (g_seg_step == STEP_FORWARD) ? "FWD" : "TRN",
            (int)g_seg_index + 1);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);
        snprintf(buf, 32, "Yaw:%+6.0f PWM:%d/%d",
            g_yaw, (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);
        snprintf(buf, 32, "Dist:%.0f cm         ",
            g_mc.odom_dist_mm / 10.0f);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    if (g_seg_index >= SQUARE_TOTAL_SEG) return 1;
    if (g_elapsed_s > SQUARE_TIMEOUT_S) return 1;
    return 0;
}

static void stop(void)
{
    Motion_Stop(&g_mc);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
    LCD_ShowString(0, 112, "SQUARE STOPPED   ", BLACK, WHITE);
}

const ModeInterface mode_square = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M4:SQUARE",
};
