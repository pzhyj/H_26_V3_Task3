/**
 * @file    mode_s_curve.c
 * @brief   M3: S弯曲线行驶 (科目二) — 灰度循迹沿S形曲线行驶
 *
 * 策略:
 *   持续前进, 灰度传感器检测黑线位置
 *   转向 PID 根据线位置偏差调整左右轮速度差
 *   沿 S 形路线行驶, 直到终点线 (全黑停止标记)
 *
 * 控制: 速度PID (内环) + 转向PID (灰度, 外环)
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/steer_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/grayscale.h"

#define SC_SPEED_CM_S       25.0f
#define SC_BASE_PWM         350
#define SC_TIMEOUT_S        20.0f

static DualSpeedController g_speed_ctrl;
static SteerController     g_steer_ctrl;
static float g_elapsed_s;

static void init(void)
{
    Speed_Init(&g_speed_ctrl, SC_BASE_PWM);
    Speed_SetTarget(&g_speed_ctrl, SC_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);

    Steer_Init(&g_steer_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 1);

    g_elapsed_s = 0.0f;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M3:S-CURVE   [▶]", BLACK, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=STOP     ", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;

    g_elapsed_s += dt;

    /* 编码器更新 */
    Speed_UpdateEncoders(&g_speed_ctrl,
        g_enc_left_pulses, g_enc_right_pulses, 1, 1);

    /* 转向 PID (灰度线位置) */
    float steer_diff = Steer_Compute(&g_steer_ctrl,
        g_gs_position, g_gs_line_detected, dt);

    /* 融合: 基准速度 + 转向差速 */
    float base_speed = SC_SPEED_CM_S;
    float left_target  = base_speed + steer_diff / 20.0f;
    float right_target = base_speed - steer_diff / 20.0f;

    /* 限幅 */
    if (left_target  < 5.0f)  left_target  = 5.0f;
    if (right_target < 5.0f)  right_target = 5.0f;
    if (left_target  > 50.0f) left_target  = 50.0f;
    if (right_target > 50.0f) right_target = 50.0f;

    Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);

    /* 速度 PID */
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

    /* 驱动 */
    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* LCD 更新 */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        char line_buf[9];
        Grayscale_Visualize(g_gs_values, line_buf);
        snprintf(buf, 32, "GS:%s E:%4d  ", line_buf, (int)g_gs_position);
        LCD_ShowString(0, 16, buf, BLACK, WHITE);

        snprintf(buf, 32, "Diff:%+5.0f mm/s  ", steer_diff);
        LCD_ShowString(0, 32, buf, BLACK, WHITE);

        snprintf(buf, 32, "L:%.0f R:%.0f cm/s",
            Speed_GetLeftSpeed_x10(&g_speed_ctrl) / 10.0f,
            Speed_GetRightSpeed_x10(&g_speed_ctrl) / 10.0f);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);

        snprintf(buf, 32, "PWM L:%3d R:%3d", (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);

        snprintf(buf, 32, "Dist:%d mm    ",
            (int)Speed_GetAverageDistance(&g_speed_ctrl));
        LCD_ShowString(0, 80, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    /* 检测停止标记: 5+ 通道同时黑 */
    if (g_gs_line_detected && g_gs_line_count >= 5) {
        return 1;
    }
    if (g_elapsed_s > SC_TIMEOUT_S) return 1;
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

const ModeInterface mode_s_curve = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M3:S-CURVE",
};
