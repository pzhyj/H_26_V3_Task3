/**
 * @file    mode_angle_memory.c
 * @brief   M5: 角度记忆 — 锁定当前 Yaw, 外力推歪后自动 pivot 回正
 *
 * 持续监控模式: 初始化时记录当前 Yaw, 之后检测到偏差 > 阈值自动纠正。
 * 只纠角度, 不纠位置。超时 60s 或按键退出。
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/robot_params.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include <math.h>

/** 角度偏差阈值 (度) — 超过此值触发纠正
 *  调大: 更不敏感(允许更多偏转); 调小: 更敏感(更频繁纠正)
 *  推荐范围: 2.0~5.0 */
#define ANGLE_MEM_THRESHOLD_DEG   3.0f

/** 纠正时 pivot 速度 (cm/s) — 原地旋转速度上限
 *  调大: 纠正更快; 调小: 更稳定
 *  推荐范围: 5~15 */
#define ANGLE_MEM_CORRECT_SPEED   10.0f

/** 纠正完成容差 (度) — 偏差小于此值认为已回正
 *  推荐范围: 1.0~3.0 */
#define ANGLE_MEM_TOLERANCE_DEG   1.5f

/** P 增益 — 角度偏差→纠正速度
 *  调大: 大偏差时纠正更快; 调小: 避免震荡
 *  推荐范围: 1.0~4.0 */
#define ANGLE_MEM_CORRECT_KP      2.0f

/** 最大监控时间 (秒) — 超时自动退出
 *  推荐范围: 30~120 */
#define ANGLE_MEM_TIMEOUT_S       60.0f

/** 纠正最小速度 (cm/s) — 确保能克服静摩擦启动
 *  即使偏差很小也要有最低速, 否则转不动 */
#define ANGLE_MEM_MIN_SPEED       2.5f

static DualSpeedController g_speed_ctrl;
static int16_t g_motor_dir_a;   /* 左轮方向: MOTOR_DIR_FWD 或 MOTOR_DIR_REV */
static int16_t g_motor_dir_b;   /* 右轮方向 */
static float    g_locked_yaw;
static float    g_elapsed_s;
static uint8_t  g_correcting;    /* 是否正在纠正 */

static void init(void)
{
    /* 初始化速度控制器 — 不需要 MotionController, 直接控制 */
    int16_t base_pwm = (int16_t)(ROBOT_PWM_OFFSET
        + ROBOT_PWM_SLOPE * ANGLE_MEM_CORRECT_SPEED);
    Speed_Init(&g_speed_ctrl, base_pwm);

    g_locked_yaw = g_yaw;  /* 锁定当前航向为参考 */
    g_elapsed_s  = 0.0f;
    g_correcting = 0;
    g_motor_dir_a = MOTOR_DIR_FWD;
    g_motor_dir_b = MOTOR_DIR_FWD;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M5:ANGLE MEM [■]", BLACK, WHITE);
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

        /* P 控制: 右转(顺时针)时 error>0, 需要减小误差
         * 右转: 左轮正转 + 右轮反转 → 原地顺时针旋转
         * 左转: 左轮反转 + 右轮正转 → 原地逆时针旋转 */
        float turn_spd = fabsf(ANGLE_MEM_CORRECT_KP * error);
        if (turn_spd < ANGLE_MEM_MIN_SPEED) turn_spd = ANGLE_MEM_MIN_SPEED;
        if (turn_spd > ANGLE_MEM_CORRECT_SPEED) turn_spd = ANGLE_MEM_CORRECT_SPEED;

        float left_target, right_target;
        if (error > 0) {
            /* 当前 yaw > 锁定 yaw → 需要右转(顺时针): 左轮前进, 右轮后退 */
            g_motor_dir_a = MOTOR_DIR_FWD;
            g_motor_dir_b = MOTOR_DIR_REV;
        } else {
            /* 当前 yaw < 锁定 yaw → 需要左转(逆时针): 左轮后退, 右轮前进 */
            g_motor_dir_a = MOTOR_DIR_REV;
            g_motor_dir_b = MOTOR_DIR_FWD;
        }
        left_target  = turn_spd;
        right_target = turn_spd;

        /* 使用 robot_params.h 中的统一 PWM 参数 */
        int16_t cur_pwm = (int16_t)(ROBOT_PWM_OFFSET
            + ROBOT_PWM_SLOPE * turn_spd);
        g_speed_ctrl.left.base_pwm  = cur_pwm;
        g_speed_ctrl.right.base_pwm = cur_pwm;

        Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);

        Speed_UpdateEncoders(&g_speed_ctrl,
            g_enc_left_delta, g_enc_right_delta, 1, 1);
        Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

        if (!g_emergency_stop) {
            Motor_Set_Speed(pwm_a, pwm_b, g_motor_dir_a, g_motor_dir_b);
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
    Speed_Stop(&g_speed_ctrl);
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
