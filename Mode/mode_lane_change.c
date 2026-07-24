/**
 * @file    mode_lane_change.c
 * @brief   M7: 变道超车 (科目三) — 检测障碍标记 → 左变道 → 超越 → 回原车道
 *
 * 策略:
 *   1. 循迹前进, 检测障碍标记 (全黑横线)
 *   2. 左转 30° 偏离原车道
 *   3. 直行一段 (超越)
 *   4. 右转 30° 回到原车道
 *   5. 恢复循迹
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/steer_controller.h"
#include "../Control/heading_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include "../BSP/grayscale.h"

typedef enum {
    LC_PHASE_CRUISE = 0,
    LC_PHASE_LEFT_TURN,
    LC_PHASE_OVERTAKE,
    LC_PHASE_RIGHT_TURN,
    LC_PHASE_REJOIN,
    LC_PHASE_DONE,
} LCPhase;

#define LC_SPEED         25.0f
#define LC_BASE_PWM      350
#define LC_TURN_ANGLE    30.0f
#define LC_OVERTAKE_DIST 300    /* mm */
#define LC_TIMEOUT_S     15.0f

static DualSpeedController g_speed_ctrl;
static SteerController     g_steer_ctrl;
static HeadingController   g_heading_ctrl;
static LCPhase g_phase;
static float g_elapsed_s;
static float g_phase_start_yaw;
static int32_t g_phase_start_dist;

static void init(void)
{
    Speed_Init(&g_speed_ctrl, LC_BASE_PWM);
    Speed_SetTarget(&g_speed_ctrl, LC_SPEED);
    Speed_ResetDistance(&g_speed_ctrl);

    Steer_Init(&g_steer_ctrl);
    Heading_Init(&g_heading_ctrl);

    g_phase = LC_PHASE_CRUISE;
    g_elapsed_s = 0.0f;
    g_phase_start_yaw = 0.0f;
    g_phase_start_dist = 0;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M7:LANE-CHG  [▶]", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;

    g_elapsed_s += dt;
    Speed_UpdateEncoders(&g_speed_ctrl,
        g_enc_left_pulses, g_enc_right_pulses, 1, 1);

    switch (g_phase) {
    case LC_PHASE_CRUISE:
        /* 循迹前进, 检测障碍标记 */
        Steer_SetEnabled(&g_steer_ctrl, 1);
        {
            float sd = Steer_Compute(&g_steer_ctrl,
                g_gs_position, g_gs_line_detected, dt);
            Speed_SetDifferential(&g_speed_ctrl,
                LC_SPEED + sd / 20.0f, LC_SPEED - sd / 20.0f);
        }
        Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

        /* 检测障碍标记 (全黑横线) */
        if (g_gs_line_detected && g_gs_line_count >= 6) {
            g_phase = LC_PHASE_LEFT_TURN;
            g_phase_start_yaw = g_yaw;
            Steer_SetEnabled(&g_steer_ctrl, 0);
            Heading_Init(&g_heading_ctrl);
            Heading_SetTarget(&g_heading_ctrl,
                g_phase_start_yaw + LC_TURN_ANGLE);
            Heading_SetEnabled(&g_heading_ctrl, 1);
        }
        break;

    case LC_PHASE_LEFT_TURN:
        /* 左转 30° */
        {
            float hd = Heading_Compute(&g_heading_ctrl, g_yaw, dt);
            Speed_SetDifferential(&g_speed_ctrl,
                LC_SPEED - hd / 10.0f, LC_SPEED + hd / 10.0f);
        }
        Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

        if (Heading_GetError(&g_heading_ctrl) < 3.0f &&
            Heading_GetError(&g_heading_ctrl) > -3.0f) {
            g_phase = LC_PHASE_OVERTAKE;
            g_phase_start_dist = Speed_GetAverageDistance(&g_speed_ctrl);
            Heading_SetTarget(&g_heading_ctrl, g_yaw); /* 锁定新航向 */
        }
        break;

    case LC_PHASE_OVERTAKE:
        /* 直行超越 */
        Heading_SetEnabled(&g_heading_ctrl, 1);
        {
            float hd = Heading_Compute(&g_heading_ctrl, g_yaw, dt);
            Speed_SetDifferential(&g_speed_ctrl,
                LC_SPEED + hd / 20.0f, LC_SPEED - hd / 20.0f);
        }
        Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

        if (Speed_GetAverageDistance(&g_speed_ctrl) - g_phase_start_dist
            >= LC_OVERTAKE_DIST) {
            g_phase = LC_PHASE_RIGHT_TURN;
            g_phase_start_yaw = g_yaw;
            Heading_SetTarget(&g_heading_ctrl,
                g_phase_start_yaw - LC_TURN_ANGLE);
        }
        break;

    case LC_PHASE_RIGHT_TURN:
        /* 右转回原车道 */
        {
            float hd = Heading_Compute(&g_heading_ctrl, g_yaw, dt);
            Speed_SetDifferential(&g_speed_ctrl,
                LC_SPEED + hd / 10.0f, LC_SPEED - hd / 10.0f);
        }
        Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

        if (Heading_GetError(&g_heading_ctrl) < 3.0f &&
            Heading_GetError(&g_heading_ctrl) > -3.0f) {
            g_phase = LC_PHASE_REJOIN;
            Steer_SetEnabled(&g_steer_ctrl, 1);
            Heading_SetEnabled(&g_heading_ctrl, 0);
        }
        break;

    case LC_PHASE_REJOIN:
        /* 恢复循迹 */
        {
            float sd = Steer_Compute(&g_steer_ctrl,
                g_gs_position, g_gs_line_detected, dt);
            Speed_SetDifferential(&g_speed_ctrl,
                LC_SPEED + sd / 20.0f, LC_SPEED - sd / 20.0f);
        }
        Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

        /* 检测到线且在正中附近 → 完成 */
        if (g_gs_line_detected &&
            g_gs_position > -10 && g_gs_position < 10) {
            g_phase = LC_PHASE_DONE;
        }
        break;

    default:
        pwm_a = 0; pwm_b = 0;
        break;
    }

    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* LCD */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        snprintf(buf, 32, "Ph:%d Err:%+4.1f   ",
            g_phase, Heading_GetError(&g_heading_ctrl));
        LCD_ShowString(0, 32, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    if (g_phase == LC_PHASE_DONE) return 1;
    if (g_elapsed_s > LC_TIMEOUT_S) return 1;
    return 0;
}

static void stop(void)
{
    Speed_Stop(&g_speed_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 0);
    Heading_SetEnabled(&g_heading_ctrl, 0);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
}

const ModeInterface mode_lane_change = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M7:LANE-CHG",
};
