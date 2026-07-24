/**
 * @file    mode_line_track.c
 * @brief   M6: 循迹巡航 (科目三) — 持续灰度循迹行驶, 含自动加减速
 *
 * 策略:
 *   持续前进, 灰度传感器检测黑线
 *   直道: 加速 (35cm/s)
 *   弯道 (线位置偏差大): 减速 (20cm/s)
 *   转向 PID 根据线位置差速纠偏
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/steer_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/grayscale.h"

#define LT_FAST_SPEED       35.0f
#define LT_SLOW_SPEED       20.0f
#define LT_BASE_PWM         380
#define LT_TIMEOUT_S        60.0f

static DualSpeedController g_speed_ctrl;
static SteerController     g_steer_ctrl;
static float g_elapsed_s;
static float g_current_target_speed;

static void init(void)
{
    Speed_Init(&g_speed_ctrl, LT_BASE_PWM);
    Speed_SetTarget(&g_speed_ctrl, LT_FAST_SPEED);
    Speed_ResetDistance(&g_speed_ctrl);

    Steer_Init(&g_steer_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 1);

    g_elapsed_s = 0.0f;
    g_current_target_speed = LT_FAST_SPEED;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M6:LINE-TRACK[▶]", BLACK, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=STOP     ", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;

    g_elapsed_s += dt;

    Speed_UpdateEncoders(&g_speed_ctrl,
        g_enc_left_pulses, g_enc_right_pulses, 1, 1);

    /* 根据线位置偏差调整速度: 偏差大 → 弯道 → 减速 */
    int16_t abs_pos = (g_gs_position > 0) ? g_gs_position : -g_gs_position;
    float target_speed = (abs_pos > 30) ? LT_SLOW_SPEED : LT_FAST_SPEED;

    /* 平滑过渡 */
    g_current_target_speed += (target_speed - g_current_target_speed) * 0.1f;

    /* 转向 PID */
    float steer_diff = Steer_Compute(&g_steer_ctrl,
        g_gs_position, g_gs_line_detected, dt);

    float left_target  = g_current_target_speed + steer_diff / 20.0f;
    float right_target = g_current_target_speed - steer_diff / 20.0f;

    if (left_target  < 3.0f)  left_target  = 3.0f;
    if (right_target < 3.0f)  right_target = 3.0f;

    Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* LCD */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        char line_buf[9];
        Grayscale_Visualize(g_gs_values, line_buf);
        snprintf(buf, 32, "GS:%s E:%4d  ", line_buf, (int)g_gs_position);
        LCD_ShowString(0, 16, buf, BLACK, WHITE);

        snprintf(buf, 32, "Spd:%.0f %s   ",
            g_current_target_speed,
            (abs_pos > 30) ? "CURVE" : "STRAIGHT");
        LCD_ShowString(0, 32, buf, BLACK, WHITE);

        snprintf(buf, 32, "L:%.0f R:%.0f cm/s",
            Speed_GetLeftSpeed_x10(&g_speed_ctrl) / 10.0f,
            Speed_GetRightSpeed_x10(&g_speed_ctrl) / 10.0f);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);

        snprintf(buf, 32, "PWM L:%3d R:%3d  ", (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);

        snprintf(buf, 32, "Dist:%d mm Time:%.0fs",
            (int)Speed_GetAverageDistance(&g_speed_ctrl), g_elapsed_s);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    if (g_elapsed_s > LT_TIMEOUT_S) return 1;
    return 0;
}

static void stop(void)
{
    Speed_Stop(&g_speed_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 0);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
}

const ModeInterface mode_line_track = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M6:LINE-TRACK",
};
