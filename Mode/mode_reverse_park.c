/**
 * @file    mode_reverse_park.c
 * @brief   M4: 倒车入库 (科目二) — 倒车检测库位线, 精确倒入指定区域
 *
 * 策略:
 *   1. 前进至库位前方
 *   2. 倒车 + 灰度循迹对准库位中线
 *   3. 到达库位底部停止线 → 停车
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/steer_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/grayscale.h"

#define RP_SPEED_CM_S       15.0f    /* 倒车慢速 */
#define RP_BASE_PWM         250
#define RP_TARGET_DIST_MM   500      /* 倒车目标距离 50cm */
#define RP_TIMEOUT_S        10.0f

static DualSpeedController g_speed_ctrl;
static SteerController     g_steer_ctrl;
static float g_elapsed_s;

static void init(void)
{
    Speed_Init(&g_speed_ctrl, RP_BASE_PWM);
    Speed_SetTarget(&g_speed_ctrl, RP_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);

    Steer_Init(&g_steer_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 1);

    g_elapsed_s = 0.0f;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M4:REV-PARK  [▶]", BLACK, WHITE);
    LCD_ShowString(0, 48, "Reverse 50cm    ", BLACK, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=STOP     ", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;

    g_elapsed_s += dt;

    Speed_UpdateEncoders(&g_speed_ctrl,
        g_enc_left_pulses, g_enc_right_pulses, -1, -1);  /* 倒车方向 */

    /* 转向 PID */
    float steer_diff = Steer_Compute(&g_steer_ctrl,
        g_gs_position, g_gs_line_detected, dt);

    float base_speed = RP_SPEED_CM_S;
    float left_target  = base_speed + steer_diff / 20.0f;
    float right_target = base_speed - steer_diff / 20.0f;

    if (left_target  < 3.0f) left_target  = 3.0f;
    if (right_target < 3.0f) right_target = 3.0f;

    Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

    /* 驱动: 两轮反转 (倒车) */
    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_REV, MOTOR_DIR_REV);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* LCD */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        int32_t dist = Speed_GetAverageDistance(&g_speed_ctrl);
        snprintf(buf, 32, "Dist:%3d/%3d mm   ",
            (int)dist, (int)RP_TARGET_DIST_MM);
        LCD_ShowString(0, 16, buf, BLACK, WHITE);

        char line_buf[9];
        Grayscale_Visualize(g_gs_values, line_buf);
        snprintf(buf, 32, "GS:%s E:%4d  ", line_buf, (int)g_gs_position);
        LCD_ShowString(0, 32, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    if (Speed_GetAverageDistance(&g_speed_ctrl) >= RP_TARGET_DIST_MM) return 1;
    if (g_elapsed_s > RP_TIMEOUT_S) return 1;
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

const ModeInterface mode_reverse_park = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M4:REV-PARK",
};
