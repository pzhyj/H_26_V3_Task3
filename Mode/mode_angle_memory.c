/**
 * @file    mode_angle_memory.c
 * @brief   M5: 角度记忆 — 锁定当前 Yaw, 外力推歪后自动 pivot 回正
 *
 * 持续监控模式: 初始化时记录当前 Yaw, 之后检测到偏差 > 阈值自动纠正。
 * 只纠角度, 不纠位置。超时 60s 或按键退出。
 */

#include "mode_common.h"
#include "../Control/motion_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include <math.h>

#define ANGLE_MEM_THRESHOLD_DEG   3.0f    /* 偏差 > 此值触发纠正 */
#define ANGLE_MEM_CORRECT_SPEED   6.0f    /* 纠正时 pivot 速度 (cm/s) */
#define ANGLE_MEM_TOLERANCE_DEG   1.5f    /* 纠正完成容差 */
#define ANGLE_MEM_CORRECT_KP      2.0f    /* P 增益 */
#define ANGLE_MEM_TIMEOUT_S       60.0f

static MotionController g_mc;
static float    g_locked_yaw;
static float    g_elapsed_s;
static uint8_t  g_correcting;    /* 是否正在纠正 */

static void init(void)
{
    Motion_Init(&g_mc);
    Motion_ResetOdom(&g_mc, g_yaw);

    g_locked_yaw = g_yaw;
    g_elapsed_s  = 0.0f;
    g_correcting = 0;

    /* 锁定航向 */
    Heading_Lock(&g_mc.heading, g_yaw);

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M5:ANGLE MEM [▶]", BLACK, WHITE);
    LCD_ShowString(0, 16, "Lock Yaw,auto fix", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;
    g_elapsed_s += dt;

    float error = g_yaw - g_locked_yaw;
    while (error >  180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;

    /* 检测偏差 */
    if (fabsf(error) > ANGLE_MEM_THRESHOLD_DEG) {
        g_correcting = 1;

        /* P 控制: 右转(顺时针)减小正误差, 左转减小负误差 */
        float turn_spd = fabsf(ANGLE_MEM_CORRECT_KP * error);
        if (turn_spd < 2.5f)  turn_spd = 2.5f;
        if (turn_spd > ANGLE_MEM_CORRECT_SPEED) turn_spd = ANGLE_MEM_CORRECT_SPEED;

        float left_target, right_target;
        if (error > 0) {
            /* 当前 yaw > 锁定 yaw, 需要右转(顺时针): 左前右后 */
            g_mc.motor_dir_a = MOTOR_DIR_FWD;
            g_mc.motor_dir_b = MOTOR_DIR_REV;
            left_target  =  turn_spd;
            right_target =  turn_spd;
        } else {
            /* 需要左转(逆时针): 左后右前 */
            g_mc.motor_dir_a = MOTOR_DIR_REV;
            g_mc.motor_dir_b = MOTOR_DIR_FWD;
            left_target  =  turn_spd;
            right_target =  turn_spd;
        }

        int16_t cur_pwm = (int16_t)(MOTION_PWM_OFFSET
            + MOTION_PWM_SLOPE * turn_spd);
        g_mc.speed.left.base_pwm  = cur_pwm;
        g_mc.speed.right.base_pwm = cur_pwm;

        Speed_SetDifferential(&g_mc.speed, left_target, right_target);

        Speed_UpdateEncoders(&g_mc.speed,
            g_enc_left_delta, g_enc_right_delta, 1, 1);
        Speed_ControlUpdate(&g_mc.speed, dt, &pwm_a, &pwm_b);

        if (!g_emergency_stop) {
            Motor_Set_Speed(pwm_a, pwm_b,
                Motion_GetDirA(&g_mc), Motion_GetDirB(&g_mc));
            g_pwm_left  = pwm_a;
            g_pwm_right = pwm_b;
        }
    } else {
        /* 在容差内: 停止 */
        if (g_correcting) {
            Motor_Stop();
            g_pwm_left  = 0;
            g_pwm_right = 0;
            g_correcting = 0;
        }
    }

    /* LCD */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        snprintf(buf, 32, "Locked:%+6.1f deg ", g_locked_yaw);
        LCD_ShowString(0, 32, buf, BLACK, WHITE);
        snprintf(buf, 32, "Now:  %+6.1f deg ", g_yaw);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);
        snprintf(buf, 32, "Err:  %+5.1f deg %s",
            error, g_correcting ? "[FIX]" : "[OK]");
        LCD_ShowString(0, 64, buf,
            g_correcting ? RED : GREEN, WHITE);
    }
}

static uint8_t is_done(void)
{
    if (g_elapsed_s > ANGLE_MEM_TIMEOUT_S) return 1;
    return 0;  /* 持续运行, 直到超时或按键 */
}

static void stop(void)
{
    Motion_Stop(&g_mc);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
    LCD_ShowString(0, 112, "ANGLE MEM STOPPED", BLACK, WHITE);
}

const ModeInterface mode_angle_memory = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M5:ANGLE MEM",
};
