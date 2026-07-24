/**
 * @file    mode_right_angle.c
 * @brief   M2: 直角转弯 (科目二) — 检测直角标记线 → 精确90°转弯
 *
 * 策略:
 *   1. 直线前进, 灰度传感器检测直角标记 (全黑线)
 *   2. 检测到后, 继续前进一段 (让车身到位)
 *   3. 执行定点转弯: 左轮反转/右轮正转, 陀螺仪监控转过90°
 *   4. 停止 → 回正 → 完成
 *
 * 控制: 灰度线检测 + 陀螺仪角度闭环
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/heading_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include "../BSP/grayscale.h"

/* ---- 状态机 ---- */
typedef enum {
    RA_PHASE_APPROACH = 0,   /* 前进, 寻找标记线 */
    RA_PHASE_ADVANCE  = 1,   /* 检测到线, 继续前进到位 */
    RA_PHASE_TURNING  = 2,   /* 执行转弯 */
    RA_PHASE_DONE     = 3,
} RAPhase;

#define RA_SPEED_CM_S       20.0f
#define RA_BASE_PWM         280
#define RA_ADVANCE_DIST_MM  50      /* 检测到线后继续前进 5cm */
#define RA_TURN_ANGLE       90.0f   /* 目标转角 */
#define RA_TIMEOUT_S        10.0f

static RAPhase g_phase;
static float g_elapsed_s;
static float g_turn_start_yaw;
static int32_t g_phase_start_dist_mm;

static DualSpeedController g_speed_ctrl;

static void init(void)
{
    Speed_Init(&g_speed_ctrl, RA_BASE_PWM);
    Speed_SetTarget(&g_speed_ctrl, RA_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);

    g_phase = RA_PHASE_APPROACH;
    g_elapsed_s = 0.0f;
    g_turn_start_yaw = 0.0f;
    g_phase_start_dist_mm = 0;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M2:RIGHT-ANGLE[▶]", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;

    g_elapsed_s += dt;

    /* 编码器更新 */
    Speed_UpdateEncoders(&g_speed_ctrl,
        g_enc_left_pulses, g_enc_right_pulses, 1, 1);

    switch (g_phase) {
    case RA_PHASE_APPROACH:
        /* 直线前进, 灰度检测直角标记 (3个以上通道同时检测到黑线) */
        Speed_SetTarget(&g_speed_ctrl, RA_SPEED_CM_S);
        Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

        if (g_gs_line_detected && g_gs_line_count >= 4) {
            /* 检测到标记线 */
            g_phase = RA_PHASE_ADVANCE;
            g_phase_start_dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);
            Speed_ResetDistance(&g_speed_ctrl);
        }
        break;

    case RA_PHASE_ADVANCE:
        /* 继续前进 5cm (让车身前轮到转角位置) */
        Speed_SetTarget(&g_speed_ctrl, RA_SPEED_CM_S);
        Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

        if (Speed_GetAverageDistance(&g_speed_ctrl) >= RA_ADVANCE_DIST_MM) {
            /* 到位, 开始转弯 */
            g_phase = RA_PHASE_TURNING;
            g_turn_start_yaw = g_yaw;
            Speed_ResetDistance(&g_speed_ctrl);
        }
        break;

    case RA_PHASE_TURNING: {
        /* 差速定点转弯: 左轮反转 / 右轮正转 */
        float turned = g_yaw - g_turn_start_yaw;
        /* 归一化到 [-180,180] */
        while (turned > 180.0f)  turned -= 360.0f;
        while (turned < -180.0f) turned += 360.0f;

        /* 距目标剩余角度 */
        float remaining = 90.0f - (turned > 0 ? turned : -turned);
        float turn_speed = (remaining > 30.0f) ? 15.0f :
                           (remaining > 10.0f) ? 8.0f : 5.0f;

        /* 左轮反转, 右轮正转 (原地右转) */
        Speed_SetDifferential(&g_speed_ctrl, -turn_speed, turn_speed);
        Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

        /* 驱动: 左轮 REV, 右轮 FWD */
        if (!g_emergency_stop) {
            Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_REV, MOTOR_DIR_FWD);
            g_pwm_left  = pwm_a;
            g_pwm_right = pwm_b;
        }

        if (turned >= 88.0f) {  /* 2° 容差 */
            g_phase = RA_PHASE_DONE;
        }
        break;
    }

    case RA_PHASE_DONE:
        pwm_a = 0; pwm_b = 0;
        break;
    }

    /* 正常直行阶段驱动 */
    if (g_phase < RA_PHASE_TURNING && !g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* LCD 更新 */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        snprintf(buf, 32, "Phase:%d Dist:%dmm ",
            g_phase, (int)Speed_GetAverageDistance(&g_speed_ctrl));
        LCD_ShowString(0, 32, buf, BLACK, WHITE);

        float turned = g_yaw - g_turn_start_yaw;
        snprintf(buf, 32, "Turned:%+5.1f/90.0", turned);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);

        snprintf(buf, 32, "PWM L:%3d R:%3d  ", (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    if (g_phase == RA_PHASE_DONE) return 1;
    if (g_elapsed_s > RA_TIMEOUT_S) return 1;
    return 0;
}

static void stop(void)
{
    Speed_Stop(&g_speed_ctrl);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
}

const ModeInterface mode_right_angle = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M2:RIGHT-ANGLE",
};
