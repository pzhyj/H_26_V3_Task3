/**
 * @file    mode_line_track.c
 * @brief   M2: 灰度巡线 + MPU6050 + 直角转弯 — 长方形轨迹 (120cm×90cm)
 *
 * 策略:
 *   直线段: 灰度 8 通道加权位置 → 转向 PID → 差速纠偏
 *   直角弯: 丢线 > 阈值 → 编码器旋转 85° → 恢复巡线
 *   MPU6050: LCD 显示 Yaw 供观察 (不参与控制, 编码器更可靠)
 *
 * 控制: 速度 PID (内环) + 灰度转向 PID (外环)
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/steer_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/grayscale.h"
#include "../BSP/mpu6050.h"
#include <math.h>

/* ---- 速度参数 ---- */
#define TRACE_FAST_SPEED_CM_S     30.0f   /* 直道速度 */
#define TRACE_SLOW_SPEED_CM_S     18.0f   /* 弯道/丢线减速 */
#define TRACE_TURN_SPEED_CM_S     20.0f   /* 原地旋转速度 */

/* ---- PWM 线性模型 ---- */
#define PWM_OFFSET                 120
#define PWM_SLOPE                  9.1f

/* ---- 直角弯参数 ---- */
#define TRACK_WIDTH_MM             208.0f
#define CORNER_LOST_MS             120     /* 丢线 > 此值 → 判定为直角弯 */
#define CORNER_TARGET_DEG          82.0f   /* 目标旋转角 (略小于90, 留余量给巡线纠正) */
#define CORNER_FWD_MS              80      /* 丢线后先直行一段过弯心 */

/* ---- 超时 ---- */
#define TRACE_TIMEOUT_S            60.0f

/* ---- 状态机 ---- */
typedef enum {
    STATE_FOLLOW = 0,   /* 正常巡线 */
    STATE_FWD,           /* 丢线后直行过弯心 */
    STATE_TURN,          /* 原地旋转 85° */
} TraceState;

static DualSpeedController g_speed_ctrl;
static SteerController     g_steer_ctrl;
static TraceState g_state;
static float g_elapsed_s;
static float g_current_target_speed;
static float g_turn_angle_deg;      /* 旋转累计角 */
static int8_t g_turn_dir;           /* 1=右转, -1=左转 */
static uint32_t g_lost_start_ms;
static uint32_t g_fwd_start_ms;
static int16_t g_last_gs_pos;       /* 丢线前最后位置, 判转弯方向 */

static void init(void)
{
    char buf[32];

    int16_t dyn_pwm = (int16_t)(PWM_OFFSET
        + PWM_SLOPE * TRACE_FAST_SPEED_CM_S);
    Speed_Init(&g_speed_ctrl, dyn_pwm);
    Speed_SetTarget(&g_speed_ctrl, TRACE_FAST_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);

    Steer_Init(&g_steer_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 1);

    g_state               = STATE_FOLLOW;
    g_elapsed_s           = 0.0f;
    g_current_target_speed = TRACE_FAST_SPEED_CM_S;
    g_turn_angle_deg      = 0.0f;
    g_turn_dir            = 1;
    g_lost_start_ms       = 0;
    g_fwd_start_ms        = 0;
    g_last_gs_pos         = 0;

    /* MPU6050 中断保持开启 — LCD 显示 Yaw, 转弯精度靠编码器 */
    DL_GPIO_clearInterruptStatus(GPIOA, MPU6050_INT_PIN_PIN);

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M2:TRACE+MPU [▶]", BLACK, WHITE);
    snprintf(buf, 32, "F:%d S:%d T:%d cm/s",
        (int)TRACE_FAST_SPEED_CM_S,
        (int)TRACE_SLOW_SPEED_CM_S,
        (int)TRACE_TURN_SPEED_CM_S);
    LCD_ShowString(0, 16, buf, BLACK, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=STOP     ", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;

    g_elapsed_s += dt;

    /* ---- 编码器更新 (所有状态都需要) ---- */
    Speed_UpdateEncoders(&g_speed_ctrl,
        g_enc_left_delta, g_enc_right_delta, 1, 1);

    /* 编码器角速率: ω = (vR-vL)/轮距 [deg/s] */
    float vL = (float)Speed_GetLeftSpeed_x10(&g_speed_ctrl) / 10.0f;
    float vR = (float)Speed_GetRightSpeed_x10(&g_speed_ctrl) / 10.0f;
    float ang_vel = (vR - vL) * 10.0f / TRACK_WIDTH_MM * 57.29578f;

    switch (g_state) {

    /* ================================================================
     *  STATE_FOLLOW: 正常灰度巡线
     * ================================================================ */
    case STATE_FOLLOW: {
        /* 保存最近有效位置 (丢线时用) */
        if (g_gs_line_detected) {
            g_last_gs_pos = g_gs_position;
        }

        /* 直道/弯道速度切换 */
        int16_t abs_pos = (g_gs_position > 0) ? g_gs_position : -g_gs_position;
        float target_speed = (abs_pos > 30)
            ? TRACE_SLOW_SPEED_CM_S : TRACE_FAST_SPEED_CM_S;
        g_current_target_speed +=
            (target_speed - g_current_target_speed) * 0.15f;

        /* 动态 BASE_PWM */
        int16_t cur_pwm = (int16_t)(PWM_OFFSET
            + PWM_SLOPE * g_current_target_speed);
        g_speed_ctrl.left.base_pwm  = cur_pwm;
        g_speed_ctrl.right.base_pwm = cur_pwm;

        /* 灰度转向 PID */
        float steer_diff = Steer_Compute(&g_steer_ctrl,
            g_gs_position, g_gs_line_detected, dt);
        float left_target  = g_current_target_speed + steer_diff / 20.0f;
        float right_target = g_current_target_speed - steer_diff / 20.0f;
        if (left_target  < 3.0f)  left_target  = 3.0f;
        if (right_target < 3.0f)  right_target = 3.0f;
        Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);

        /* 丢线检测 → 进入直行过弯阶段 */
        if (!g_gs_line_detected) {
            if (g_lost_start_ms == 0) {
                g_lost_start_ms = g_sys_time_ms;
            }
            if (g_sys_time_ms - g_lost_start_ms > CORNER_LOST_MS) {
                /* 判定为直角弯 */
                g_state         = STATE_FWD;
                g_fwd_start_ms  = g_sys_time_ms;
                g_turn_dir      = (g_last_gs_pos > 0) ? 1 : -1;
                g_turn_angle_deg = 0.0f;
                Steer_Reset(&g_steer_ctrl);   /* 清转向 PID */
            }
        } else {
            g_lost_start_ms = 0;  /* 线回来了, 重置 */
        }
        break;
    }

    /* ================================================================
     *  STATE_FWD: 丢线后直行一小段 (过弯心, 给旋转留空间)
     * ================================================================ */
    case STATE_FWD: {
        /* 直行, 速度稍降 */
        float fwd_speed = TRACE_SLOW_SPEED_CM_S;
        int16_t cur_pwm = (int16_t)(PWM_OFFSET + PWM_SLOPE * fwd_speed);
        g_speed_ctrl.left.base_pwm  = cur_pwm;
        g_speed_ctrl.right.base_pwm = cur_pwm;
        Speed_SetTarget(&g_speed_ctrl, fwd_speed);

        if (g_sys_time_ms - g_fwd_start_ms > CORNER_FWD_MS) {
            /* 直行结束, 开始旋转 */
            g_state = STATE_TURN;
            g_turn_angle_deg = 0.0f;
            Speed_ResetDistance(&g_speed_ctrl);
        }
        break;
    }

    /* ================================================================
     *  STATE_TURN: 原地旋转 ~85°, 编码器算角
     * ================================================================ */
    case STATE_TURN: {
        g_turn_angle_deg += ang_vel * dt;

        /* 旋转: 一轮正转、一轮反转 = 原地 pivot
         * 右转: 左轮正、右轮负; 左转: 左轮负、右轮正 */
        float turn_spd = TRACE_TURN_SPEED_CM_S;
        float left_target  =  g_turn_dir * turn_spd;
        float right_target = -g_turn_dir * turn_spd;

        int16_t cur_pwm = (int16_t)(PWM_OFFSET + PWM_SLOPE * turn_spd);
        g_speed_ctrl.left.base_pwm  = cur_pwm;
        g_speed_ctrl.right.base_pwm = cur_pwm;
        Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);

        /* 旋转到位 → 或线已回来 → 回到巡线 */
        float abs_angle = (g_turn_angle_deg > 0)
            ? g_turn_angle_deg : -g_turn_angle_deg;
        if (abs_angle >= CORNER_TARGET_DEG || g_gs_line_detected) {
            g_state          = STATE_FOLLOW;
            g_lost_start_ms  = 0;
            Steer_Reset(&g_steer_ctrl);
            Speed_ResetDistance(&g_speed_ctrl);
            g_current_target_speed = TRACE_FAST_SPEED_CM_S;
        }
        break;
    }
    } /* end switch */

    /* ---- 速度 PID + 驱动 ---- */
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);
    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* ---- LCD 刷新 (每 200ms) ---- */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;

        /* 灰度可视化 */
        char line_buf[9];
        Grayscale_Visualize(g_gs_values, line_buf);
        snprintf(buf, 32, "GS:%s E:%+4d  ", line_buf, (int)g_gs_position);
        LCD_ShowString(0, 32, buf, BLACK, WHITE);

        /* 状态 + 速度 + 速度实测 */
        const char *state_str;
        switch (g_state) {
            case STATE_FOLLOW: state_str = "FOLLOW "; break;
            case STATE_FWD:    state_str = "FWD->  "; break;
            case STATE_TURN:   state_str = "TURN   "; break;
            default:           state_str = "???    "; break;
        }
        snprintf(buf, 32, "%s Spd:%.0f cm/s", state_str, g_current_target_speed);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);

        snprintf(buf, 32, "VR:%.0f VL:%.0f cm/s", vR, vL);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);

        /* 转弯进度 + 电机 PWM */
        if (g_state == STATE_TURN) {
            float abs_ang = (g_turn_angle_deg > 0)
                ? g_turn_angle_deg : -g_turn_angle_deg;
            snprintf(buf, 32, "Turn:%2.0f/%.0f %s",
                abs_ang, CORNER_TARGET_DEG,
                (g_turn_dir > 0) ? "R" : "L");
        } else {
            snprintf(buf, 32, "PWM L:%3d R:%3d  ", (int)pwm_a, (int)pwm_b);
        }
        LCD_ShowString(0, 80, buf, BLACK, WHITE);

        /* Yaw (MPU6050) + 距离 */
        snprintf(buf, 32, "Yaw:%+5.0f D:%dcm",
            g_yaw, (int)(Speed_GetAverageDistance(&g_speed_ctrl) / 10));
        LCD_ShowString(0, 96, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    if (g_elapsed_s > TRACE_TIMEOUT_S) return 1;
    return 0;
}

static void stop(void)
{
    Speed_Stop(&g_speed_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 0);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;

    LCD_ShowString(0, 112, "TRACE STOPPED    ", BLACK, WHITE);
}

const ModeInterface mode_line_track = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M2:TRACE+MPU",
};
