/**
 * @file    mode_line_track.c
 * @brief   M2: 循线一圈 — H题 Task2 循黑线顺时针一圈 + 精确停A点
 *
 * 【赛道】A→B 150cm直 → B→C 157cm半圆弧 → C→D 150cm直 → D→A 157cm半圆弧
 * 【总长】614cm  【时限】≤20s  【停车】≤2cm
 *
 * 【策略】
 *   全程匀速 + 弯道前馈偏置(右转辅助)
 *   第二个弯道(DA)降速到15cm/s
 *   停车: dist>590 + yaw归零 + >=3路全黑 → 立刻抱死
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/steer_controller.h"
#include "../Control/robot_params.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/grayscale.h"
#include <math.h>
#include <stdio.h>

/* ---- 阶段 ---- */
typedef enum {
    PHASE_ACCEL,
    PHASE_RUN,      /* 全程匀速 + 弯道偏置 */
    PHASE_STOP
} Task2Phase;

/* ---- 状态 ---- */
static DualSpeedController g_speed_ctrl;
static SteerController     g_steer_ctrl;
static Task2Phase g_phase;
static float g_total_dist_cm;
static float g_speed_cm_s;
static float g_target_speed;
static uint32_t g_task_start_ms;
static uint32_t g_lap_time_ms;
static float g_stop_dist_error;
static float g_start_yaw;       /* 启动时快照的yaw */

/* ---- yaw辅助 ---- */
static float nyaw(float y) {
    while (y < 0) y += 360; while (y >= 360) y -= 360; return y;
}
static float yerr(float t, float a) {
    float d = t - a; while (d > 180) d -= 360; while (d < -180) d += 360;
    return (d > 0) ? d : -d;
}

/* ---- 弯道前馈偏置 ---- */
static float curve_bias(float d)
{
    float b = 0, T = CURVE_TRANSITION_CM;
    if (d >= SEG_AB_STRAIGHT_END_CM && d < SEG_AB_STRAIGHT_END_CM + T)
        b = CURVE_STEER_BIAS * (d - SEG_AB_STRAIGHT_END_CM) / T;
    else if (d >= SEG_AB_STRAIGHT_END_CM + T && d < SEG_BC_CURVE_END_CM - T)
        b = CURVE_STEER_BIAS;
    else if (d >= SEG_BC_CURVE_END_CM - T && d < SEG_BC_CURVE_END_CM)
        b = CURVE_STEER_BIAS * (SEG_BC_CURVE_END_CM - d) / T;
    else if (d >= SEG_CD_STRAIGHT_END_CM && d < SEG_CD_STRAIGHT_END_CM + T)
        b = CURVE_STEER_BIAS * (d - SEG_CD_STRAIGHT_END_CM) / T;
    else if (d >= SEG_CD_STRAIGHT_END_CM + T && d < TRACK_TOTAL_LENGTH_CM - T)
        b = CURVE_STEER_BIAS;
    else if (d >= TRACK_TOTAL_LENGTH_CM - T)
        b = CURVE_STEER_BIAS * (TRACK_TOTAL_LENGTH_CM - d) / T;
    return b;
}

/* ================================================================== */

static void init(void)
{
    int16_t bp = (int16_t)(ROBOT_PWM_OFFSET + ROBOT_PWM_SLOPE * TASK2_SPEED_CM_S);
    Speed_Init(&g_speed_ctrl, bp);
    Speed_SetTarget(&g_speed_ctrl, TASK2_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);
    Steer_Init(&g_steer_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 1);

    g_phase = PHASE_ACCEL;
    g_total_dist_cm = 0;
    g_speed_cm_s = 0;
    g_target_speed = TASK2_SPEED_CM_S;
    g_stop_dist_error = 0;
    g_start_yaw = g_yaw;            /* 快照启动时yaw */
    g_task_start_ms = g_sys_time_ms;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M2:H-Task2 LAP", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    float dc, sd, lt, rt;
    int16_t pa, pb;

    /* 1. 里程 */
    {
        float dl = (float)g_enc_left_delta * ROBOT_MM_PER_PULSE * 0.1f;
        float dr = (float)g_enc_right_delta * ROBOT_MM_PER_PULSE * 0.1f;
        dc = (dl + dr) * 0.5f;
        g_total_dist_cm += dc;
        Speed_UpdateEncoders(&g_speed_ctrl, g_enc_left_delta, g_enc_right_delta, 1, 1);
        if (dt > 0.001f) g_speed_cm_s = dc / dt;
    }

    /* 2. 阶段切换 + 速度 */
    switch (g_phase) {
    case PHASE_ACCEL:
        g_target_speed = TASK2_SPEED_CM_S * 0.5f;
        if (g_speed_cm_s > TASK2_SPEED_CM_S * 0.4f) g_phase = PHASE_RUN;
        break;
    case PHASE_RUN:
        g_target_speed = TASK2_SPEED_CM_S;  /* 全程匀速 */
        break;
    case PHASE_STOP:
    default:
        g_target_speed = 0;
        break;
    }

    /* 3. 停车: >14s + dist>590 + yaw归零(偏差<15°) + >=3路黑 → 立刻抱死 */
    if ((g_sys_time_ms - g_task_start_ms) > 14000
        && g_total_dist_cm > 590.0f
        && yerr(g_start_yaw, g_yaw) < 15.0f
        && g_gs_line_count >= 3) {
        g_phase = PHASE_STOP;
        g_target_speed = 0;
    }
    /* 614cm 兜底 */
    if (g_total_dist_cm >= TRACK_TOTAL_LENGTH_CM) {
        g_phase = PHASE_STOP;
        g_target_speed = 0;
    }

    /* 4. 转向: PID + 弯道偏置 */
    sd = Steer_Compute(&g_steer_ctrl, g_gs_position, g_gs_line_detected, dt)
       + curve_bias(g_total_dist_cm);
    lt = g_target_speed + sd * 0.05f;
    rt = g_target_speed - sd * 0.05f;
    if (lt < 3) lt = 3;
    if (rt < 3) rt = 3;
    Speed_SetDifferential(&g_speed_ctrl, lt, rt);

    /* 5. BASE_PWM + 右轮补偿 + 驱动 */
    {
        int16_t bp = (int16_t)(ROBOT_PWM_OFFSET + ROBOT_PWM_SLOPE * g_target_speed);
        g_speed_ctrl.left.base_pwm = bp;
        g_speed_ctrl.right.base_pwm = bp;
    }
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pa, &pb);
    pb = (int16_t)((float)pb * ROBOT_PWM_RIGHT_FACTOR);
    if (!g_emergency_stop && g_phase != PHASE_STOP) {
        Motor_Set_Speed(pa, pb, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left = pa; g_pwm_right = pb;
    } else {
        Motor_Stop(); g_pwm_left = 0; g_pwm_right = 0;
    }

    /* 6. LCD 5Hz */
    { static uint8_t r = 0; if (++r >= 20) { r = 0;
        uint32_t el = g_sys_time_ms - g_task_start_ms;
        snprintf(buf, 32, "T:%d.%02d Y:%3.0f", (int)(el/1000), (int)((el%1000)/10), g_yaw);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);
        snprintf(buf, 32, "D:%d/%d S:%d", (int)g_total_dist_cm, (int)TRACK_TOTAL_LENGTH_CM, (int)g_speed_cm_s);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);
        char gs[9]; Grayscale_Visualize(g_gs_values, gs);
        snprintf(buf, 32, "GS:%s n=%d", gs, g_gs_line_count);
        LCD_ShowString(0, 80, buf, (g_gs_line_count>=3)?RED:BLACK, WHITE);
    }}
}

static uint8_t is_done(void)
{
    if (g_phase == PHASE_STOP) {
        g_lap_time_ms = g_sys_time_ms - g_task_start_ms;
        g_stop_dist_error = g_total_dist_cm - TRACK_TOTAL_LENGTH_CM;
        if (g_stop_dist_error < 0) g_stop_dist_error = -g_stop_dist_error;
        return 1;
    }
    if (g_sys_time_ms - g_task_start_ms > 30000) return 1;
    return 0;
}

static void stop(void)
{
    Speed_Stop(&g_speed_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 0);
    Motor_Stop();
    g_pwm_left = 0; g_pwm_right = 0;

    char buf[32];
    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M2:H-Task2 DONE", GREEN, WHITE);
    snprintf(buf, 32, "Time: %d.%02ds", (int)(g_lap_time_ms/1000), (int)((g_lap_time_ms%1000)/10));
    LCD_ShowString(0, 24, buf, BLACK, WHITE);
    snprintf(buf, 32, "Dist: %d / %dcm", (int)g_total_dist_cm, (int)TRACK_TOTAL_LENGTH_CM);
    LCD_ShowString(0, 48, buf, BLACK, WHITE);
    snprintf(buf, 32, "Err: %.1fcm", g_stop_dist_error);
    LCD_ShowString(0, 72, buf, (g_stop_dist_error <= 2.0f) ? GREEN : RED, WHITE);
    if (g_stop_dist_error <= 2.0f)
        LCD_ShowString(0, 96, "PASS!", GREEN, WHITE);
    else
        LCD_ShowString(0, 96, "FAIL", RED, WHITE);
}

const ModeInterface mode_line_track = {
    .init = init, .update = update, .is_done = is_done, .stop = stop,
    .name = "M2:H-Task2 LAP",
};
