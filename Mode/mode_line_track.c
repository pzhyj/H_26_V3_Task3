/**
 * @file    mode_line_track.c
 * @brief   M2: 灰度巡线 + 陀螺仪角度环 — 长方形轨迹 (120cm×90cm)
 *
 * 策略 (竞速级, 全程不停车):
 *   直线段: 灰度 8 通道差比和差 → 转向 PID → 差速纠偏
 *   短丢线 (<60ms): 忽略, 可能是噪声
 *   中丢线 (60~200ms): 切陀螺仪角度环维持方向, 减速等线回来
 *   长丢线 (>200ms, 直角弯): 陀螺仪闭环控角转弯 + 灰度搜索回线
 *
 * 控制: 速度 PID (内环) + 灰度转向 PID (外环) + 陀螺仪航向 PID (丢线外环)
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/steer_controller.h"
#include "../Control/heading_controller.h"
#include "../Control/robot_params.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/grayscale.h"
#include "../BSP/mpu6050.h"
#include <math.h>

/* ---- 速度参数 ---- */
#define TRACE_FAST_SPEED_CM_S     35.0f   /* 直道速度 */
#define TRACE_SLOW_SPEED_CM_S     22.0f   /* 弯道减速 */
#define HOLD_SPEED_CM_S           18.0f   /* 丢线角度环维持时速度 */
#define TURN_SPEED_CM_S           12.0f   /* 转弯搜索速度 (慢速防冲过头) */
#define SHORT_LOST_MS              60      /* 短丢线→忽略噪声 */
#define LONG_LOST_MS               200     /* 长丢线→判定直角弯, 触发陀螺仪转弯 */
#define TURN_TARGET_DEG            87.0f   /* 目标转角 (略<90°, 留余量给灰度捕捉) */
#define TURN_TIMEOUT_S             3.0f    /* 转弯超时→停车报错 */
#define TURN_DIR_THRESHOLD         5       /* |last_pos|>5 判为有方向偏, 否则默认右转 */

/* ---- 超时 ---- */
#define TRACE_TIMEOUT_S            60.0f

/* ---- 状态机 ---- */
typedef enum {
    STATE_FOLLOW = 0,   /* 正常巡线:        灰度PID纠偏 */
    STATE_HOLD,          /* 短丢线维持:      角度环锁定方向, 减速等线 */
    STATE_TURN,          /* 直角弯:          陀螺仪控角转弯 + 灰度搜索 */
} TraceState;

static DualSpeedController g_speed_ctrl;
static SteerController     g_steer_ctrl;
static HeadingController   g_heading_ctrl;
static TraceState g_state;
static float g_elapsed_s;
static float g_current_target_speed;
static float g_turn_elapsed_s;      /* 转弯阶段计时 */
static int8_t g_turn_dir;           /* 1=右转, -1=左转 */
static uint32_t g_lost_start_ms;
static int16_t g_last_gs_pos;       /* 丢线前最后位置, 判转弯方向 */
static uint8_t g_motor_dir_a;       /* 左轮方向 (STATE_TURN 中动态设置) */
static uint8_t g_motor_dir_b;       /* 右轮方向 */

static void init(void)
{
    char buf[32];

    int16_t dyn_pwm = (int16_t)(ROBOT_PWM_OFFSET
        + ROBOT_PWM_SLOPE * TRACE_FAST_SPEED_CM_S);
    Speed_Init(&g_speed_ctrl, dyn_pwm);
    Speed_SetTarget(&g_speed_ctrl, TRACE_FAST_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);

    Steer_Init(&g_steer_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 1);

    Heading_Init(&g_heading_ctrl);

    g_state               = STATE_FOLLOW;
    g_elapsed_s           = 0.0f;
    g_current_target_speed = TRACE_FAST_SPEED_CM_S;
    g_turn_elapsed_s      = 0.0f;
    g_turn_dir            = 1;
    g_lost_start_ms       = 0;
    g_last_gs_pos         = 0;

    /* MPU6050 中断保持开启 — 角度环需要 Yaw 数据 */
    DL_GPIO_clearInterruptStatus(GPIOA, MPU6050_INT_PIN_PIN);

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M2:TRACE+GYRO[▶]", BLACK, WHITE);
    snprintf(buf, 32, "F:%d S:%d H:%d T:%d",
        (int)TRACE_FAST_SPEED_CM_S, (int)TRACE_SLOW_SPEED_CM_S,
        (int)HOLD_SPEED_CM_S, (int)TURN_SPEED_CM_S);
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
    float ang_vel = (vR - vL) * 10.0f / ROBOT_TRACK_WIDTH_MM * 57.29578f;

    /* ---- 丢线计时 (所有状态共享) ---- */
    uint32_t lost_duration = 0;
    if (!g_gs_line_detected) {
        if (g_lost_start_ms == 0) {
            g_lost_start_ms = g_sys_time_ms;
        }
        lost_duration = g_sys_time_ms - g_lost_start_ms;
    }

    switch (g_state) {

    /* ================================================================
     *  STATE_FOLLOW: 正常灰度巡线
     * ================================================================ */
    case STATE_FOLLOW: {
        /* 保存最近有效位置 (丢线时判断转弯方向用) */
        if (g_gs_line_detected) {
            g_last_gs_pos = g_gs_position;
            g_lost_start_ms = 0;  /* 线在, 清零丢线计时 */
        }

        /* 直道/弯道速度切换 (差比和差位置阈值: 20=偏离外侧两通道) */
        int16_t abs_pos = (g_gs_position > 0) ? g_gs_position : -g_gs_position;
        float target_speed = (abs_pos > 20)
            ? TRACE_SLOW_SPEED_CM_S : TRACE_FAST_SPEED_CM_S;
        g_current_target_speed +=
            (target_speed - g_current_target_speed) * 0.15f;  /* EMA 平滑 */

        /* 动态 BASE_PWM */
        int16_t cur_pwm = (int16_t)(ROBOT_PWM_OFFSET
            + ROBOT_PWM_SLOPE * g_current_target_speed);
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

        /* ---- 丢线检测 ---- */
        if (lost_duration > LONG_LOST_MS) {
            /* 长丢线: 判定为直角弯 → 陀螺仪转弯 */
            g_state = STATE_TURN;
            g_turn_elapsed_s = 0.0f;
            g_turn_dir = (g_last_gs_pos > TURN_DIR_THRESHOLD) ? 1
                       : (g_last_gs_pos < -TURN_DIR_THRESHOLD) ? -1 : 1;
            /* 锁定当前 Yaw, 目标角 = 当前角 + dir × 87° */
            Heading_Lock(&g_heading_ctrl, g_yaw);
            Heading_SetTarget(&g_heading_ctrl,
                g_yaw + g_turn_dir * TURN_TARGET_DEG);
            Heading_SetEnabled(&g_heading_ctrl, 1);
            Steer_Reset(&g_steer_ctrl);
        } else if (lost_duration > SHORT_LOST_MS) {
            /* 中丢线: 切角度环维持方向 */
            g_state = STATE_HOLD;
            Heading_Lock(&g_heading_ctrl, g_yaw);
            Heading_SetEnabled(&g_heading_ctrl, 1);
            Steer_Reset(&g_steer_ctrl);
        }
        break;
    }

    /* ================================================================
     *  STATE_HOLD: 短丢线 → 角度环锁定方向, 减速等线回来
     * ================================================================ */
    case STATE_HOLD: {
        float hold_speed = HOLD_SPEED_CM_S;
        int16_t cur_pwm = (int16_t)(ROBOT_PWM_OFFSET + ROBOT_PWM_SLOPE * hold_speed);
        g_speed_ctrl.left.base_pwm  = cur_pwm;
        g_speed_ctrl.right.base_pwm = cur_pwm;

        /* 航向 PID 维持丢线前方向 */
        float heading_diff = Heading_Compute(&g_heading_ctrl, g_yaw, dt);
        float left_target  = hold_speed + heading_diff / 20.0f;
        float right_target = hold_speed - heading_diff / 20.0f;
        if (left_target  < 3.0f)  left_target  = 3.0f;
        if (right_target < 3.0f)  right_target = 3.0f;
        Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);

        /* 线回来了 → 恢复巡线 */
        if (g_gs_line_detected) {
            g_state = STATE_FOLLOW;
            g_lost_start_ms = 0;
            Heading_SetEnabled(&g_heading_ctrl, 0);
        }
        /* 丢线升级为长丢线 → 直角弯 */
        else if (lost_duration > LONG_LOST_MS) {
            g_state = STATE_TURN;
            g_turn_elapsed_s = 0.0f;
            g_turn_dir = (g_last_gs_pos > TURN_DIR_THRESHOLD) ? 1
                       : (g_last_gs_pos < -TURN_DIR_THRESHOLD) ? -1 : 1;
            Heading_SetTarget(&g_heading_ctrl,
                g_heading_ctrl.reference_yaw + g_turn_dir * TURN_TARGET_DEG);
        }
        break;
    }

    /* ================================================================
     *  STATE_TURN: 直角弯 → 陀螺仪闭环控角 + 灰度搜索回线
     * ================================================================ */
    case STATE_TURN: {
        g_turn_elapsed_s += dt;

        /* 转弯: 一轮正转、一轮反转 = 原地 pivot turn
         * 方向由 g_turn_dir 决定, 速度目标全部为正值
         * (方向通过 Motor_Set_Speed 的 dir_a/dir_b 参数控制)
         *
         * 右转 (g_turn_dir=1):  左轮 FWD, 右轮 REV
         * 左转 (g_turn_dir=-1): 左轮 REV, 右轮 FWD
         *
         * ⚠️ 修复前: Motor_Set_Speed 永远传 MOTOR_DIR_FWD,
         *   导致 STATE_TURN 中反转轮不转, 转弯无力 */
        float turn_spd = TURN_SPEED_CM_S;
        int16_t cur_pwm = (int16_t)(ROBOT_PWM_OFFSET + ROBOT_PWM_SLOPE * turn_spd);
        g_speed_ctrl.left.base_pwm  = cur_pwm;
        g_speed_ctrl.right.base_pwm = cur_pwm;

        /* 设置转弯方向 */
        if (g_turn_dir > 0) {
            /* 右转: 左前右后 */
            g_motor_dir_a = MOTOR_DIR_FWD;
            g_motor_dir_b = MOTOR_DIR_REV;
        } else {
            /* 左转: 左后右前 */
            g_motor_dir_a = MOTOR_DIR_REV;
            g_motor_dir_b = MOTOR_DIR_FWD;
        }

        /* 用航向 PID 控制转弯角度 — 修正量为差速叠加
         * 速度目标全部正值, 方向由上面的 dir_a/dir_b 控制 */
        float heading_diff = Heading_Compute(&g_heading_ctrl, g_yaw, dt);
        float left_target  = turn_spd + heading_diff / 20.0f;
        float right_target = turn_spd - heading_diff / 20.0f;
        /* 限幅: 单轮速度不超过基准的 150% */
        float spd_max = turn_spd * 1.5f;
        if (left_target  > spd_max) left_target  = spd_max;
        if (left_target  < 1.0f)   left_target  = 1.0f;
        if (right_target > spd_max) right_target = spd_max;
        if (right_target < 1.0f)   right_target  = 1.0f;
        Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);

        /* 退出条件1: 线回来了 (灰度重新捕捉到黑线) */
        if (g_gs_line_detected) {
            g_state = STATE_FOLLOW;
            g_lost_start_ms = 0;
            Heading_SetEnabled(&g_heading_ctrl, 0);
            Steer_Reset(&g_steer_ctrl);
            Speed_ResetDistance(&g_speed_ctrl);
            g_current_target_speed = TRACE_SLOW_SPEED_CM_S;  /* 出弯先慢速 */
        }
        /* 退出条件2: 转到目标角度 (线的位置太远灰度看不到, 但陀螺仪到位了) */
        else if (fabsf(Heading_GetError(&g_heading_ctrl)) < 3.0f) {
            g_state = STATE_FOLLOW;
            g_lost_start_ms = 0;
            Heading_SetEnabled(&g_heading_ctrl, 0);
            Steer_Reset(&g_steer_ctrl);
            Speed_ResetDistance(&g_speed_ctrl);
            g_current_target_speed = TRACE_SLOW_SPEED_CM_S;
        }
        /* 退出条件3: 超时保护 */
        else if (g_turn_elapsed_s > TURN_TIMEOUT_S) {
            g_emergency_stop = 1;
            Heading_SetEnabled(&g_heading_ctrl, 0);
            Motor_Stop();
            LCD_ShowString(0, 112, "TURN TIMEOUT!    ", RED, WHITE);
        }
        break;
    }
    } /* end switch */

    /* ---- 速度 PID + 驱动 ----
     * ⚠️ STATE_TURN 中需要根据 g_turn_dir 动态设置方向,
     *   否则转弯时反转的轮子不会转 */
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);
    if (!g_emergency_stop) {
        uint8_t dir_a = (g_state == STATE_TURN) ? g_motor_dir_a : MOTOR_DIR_FWD;
        uint8_t dir_b = (g_state == STATE_TURN) ? g_motor_dir_b : MOTOR_DIR_FWD;
        Motor_Set_Speed(pwm_a, pwm_b, dir_a, dir_b);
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

        /* 状态 + 速度 */
        const char *state_str;
        switch (g_state) {
            case STATE_FOLLOW: state_str = "FOLLOW "; break;
            case STATE_HOLD:   state_str = "HOLD   "; break;
            case STATE_TURN:   state_str = "TURN   "; break;
            default:           state_str = "???    "; break;
        }
        snprintf(buf, 32, "%s Spd:%.0f cm/s", state_str, g_current_target_speed);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);

        snprintf(buf, 32, "VR:%.0f VL:%.0f cm/s", vR, vL);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);

        /* 航向 + 转弯进度 */
        if (g_state == STATE_TURN || g_state == STATE_HOLD) {
            float hdg_err = Heading_GetError(&g_heading_ctrl);
            snprintf(buf, 32, "Yaw:%+5.0f HdgE:%+4.0f",
                g_yaw, hdg_err);
            LCD_ShowString(0, 80, buf, BLACK, WHITE);
        } else {
            snprintf(buf, 32, "PWM L:%3d R:%3d  ", (int)pwm_a, (int)pwm_b);
            LCD_ShowString(0, 80, buf, BLACK, WHITE);
        }

        /* Yaw + 距离 */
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
    Heading_SetEnabled(&g_heading_ctrl, 0);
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
    .name    = "M2:TRACE+GYRO",
};
