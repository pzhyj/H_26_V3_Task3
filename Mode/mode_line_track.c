/**
 * @file    mode_line_track.c
 * @brief   M2: 循线一圈 — H题 Task2 循黑线顺时针一圈 + 精确停A点 + 计时
 *
 * 【赛题要求 (16分)】
 *   小车从 A 点按键启动，沿黑线顺时针行驶一圈回到 A 点停下。
 *   行驶总时间 ≤20s，停车偏差 ≤2cm。
 *
 * 【赛道形状 (顺时针, 从A点出发)】
 *   A→B: 直线 150cm
 *   B→C: 半圆弧(右转) ≈157cm (R=0.5m, 弧长=π×0.5)
 *   C→D: 直线 150cm
 *   D→A: 半圆弧(右转) ≈157cm
 *   总周长: 150+157+150+157 = 614cm
 *
 * 【控制架构】
 *   双层 PID 级联:
 *     外环 (转向): 灰度线位置 → Steer PID → 左右轮差速
 *     内环 (速度): 目标速度 → Speed PID → PWM 修正 + BASE_PWM 前馈
 *
 *   状态机: ACCEL → AB → BC → CD → DA → DECEL → STOP
 *
 * 【关键改进 (vs 旧版长方形巡线)】
 *   1. 编码器里程计 — 累积距离判断赛道分段, 不再依赖丢线检测直角弯
 *   2. 弯道前馈 — 已知弯道曲率, 提前叠加差速偏置 + 降速
 *   3. 启停线检测 — ≥4 路灰度同时见黑 + 已行 >50cm → 确认 A 点
 *   4. 梯形减速 — 检测到启停线后线性降速 → 硬刹车精确停车
 *   5. 计时显示 — 实时 LCD 显示已用时间, 停车后显示总时间
 *
 * 【实车调参顺序】
 *   第1步: 灰度阈值 — 调传感器电位器直到 LCD 上黑线全 #, 白底全 _
 *   第2步: 纯 PWM 直走 — 固定 PWM 看车能否走直线, 偏左则增大 RIGHT_FACTOR
 *   第3步: 调转向 KP — 从 1.6 递增, 直到弯道能切过但直道不蛇形
 *   第4步: 调转向 KD — 直道小幅摆动时增大 KD
 *   第5步: 加速度环 — 加上速度 PID, 先调 KP 再调 KI
 *   第6步: 调弯道速度 — 弯道冲出则降 TASK2_SPEED_CM_S 或 CURVE_SPEED_FACTOR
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

/* ============================================================================
 *  任务阶段枚举
 * ============================================================================ */

typedef enum {
    PHASE_ACCEL,        /**< 加速阶段: 半速起步, 防止打滑 */
    PHASE_AB,           /**< AB 直线段: 全速 35cm/s + 灰度 PID 巡线 */
    PHASE_BC,           /**< BC 弯道段: 降速 25cm/s + 弯道差速偏置 */
    PHASE_CD,           /**< CD 直线段: 全速恢复 */
    PHASE_DA,           /**< DA 弯道段: 降速 + 弯道偏置 */
    PHASE_DECEL,        /**< 减速阶段: 检测到启停线, 线性降速 */
    PHASE_STOP          /**< 停车完成: 硬刹车抱死 */
} Task2Phase;

/* ============================================================================
 *  静态变量
 * ============================================================================ */

static DualSpeedController g_speed_ctrl;
static SteerController     g_steer_ctrl;

static Task2Phase g_phase;              /**< 当前阶段 */
static float g_total_dist_cm;           /**< 累计行驶距离 (cm) */
static float g_speed_cm_s;              /**< 当前速度 (cm/s) */
static float g_target_speed;            /**< 目标巡航速度 (cm/s) */
static uint32_t g_task_start_ms;        /**< 任务开始时间 (ms) */
static uint32_t g_lap_time_ms;          /**< 一圈用时 (ms) */
static float g_stop_dist_error;         /**< 停车距离误差 (cm) */
static uint8_t g_cross_detected;        /**< A 点交叉检测标志 */
static uint8_t g_stop_line_confirmed;   /**< 启停线确认计数 */

/* ============================================================================
 *  内部函数
 * ============================================================================ */

/**
 * @brief  赛道分段查表 — 根据里程计返回弯道固定差速偏置
 *
 * 【过渡区设计】
 *   弯道出入口各设 15cm 过渡区，偏置线性渐变而非阶跃。
 *   好处: 消除直弯切换处的顿挫感，弯道结束时自然平行于直线。
 *
 * @param  dist_cm  累计行驶距离 (cm)
 * @return 差速偏置 (mm/s), 正值=右转
 */
static float track_curve_bias(float dist_cm)
{
    float bias = 0.0f;
    float T = CURVE_TRANSITION_CM;

    /* BC 弯道入口过渡 (150→165cm): 偏置从 0 渐变到 CURVE_STEER_BIAS */
    if (dist_cm >= SEG_AB_STRAIGHT_END_CM && dist_cm < SEG_AB_STRAIGHT_END_CM + T) {
        bias = CURVE_STEER_BIAS * (dist_cm - SEG_AB_STRAIGHT_END_CM) / T;
    }
    /* BC 弯道中央 (165→292cm): 全偏置 */
    else if (dist_cm >= SEG_AB_STRAIGHT_END_CM + T && dist_cm < SEG_BC_CURVE_END_CM - T) {
        bias = CURVE_STEER_BIAS;
    }
    /* BC 弯道出口过渡 (292→307cm): 偏置渐变到 0 */
    else if (dist_cm >= SEG_BC_CURVE_END_CM - T && dist_cm < SEG_BC_CURVE_END_CM) {
        bias = CURVE_STEER_BIAS * (SEG_BC_CURVE_END_CM - dist_cm) / T;
    }
    /* DA 弯道入口过渡 (457→472cm) */
    else if (dist_cm >= SEG_CD_STRAIGHT_END_CM && dist_cm < SEG_CD_STRAIGHT_END_CM + T) {
        bias = CURVE_STEER_BIAS * (dist_cm - SEG_CD_STRAIGHT_END_CM) / T;
    }
    /* DA 弯道中央 (472→599cm) */
    else if (dist_cm >= SEG_CD_STRAIGHT_END_CM + T && dist_cm < TRACK_TOTAL_LENGTH_CM - T) {
        bias = CURVE_STEER_BIAS;
    }
    /* DA 弯道出口过渡 (599→614cm): 渐变归零 */
    else if (dist_cm >= TRACK_TOTAL_LENGTH_CM - T) {
        bias = CURVE_STEER_BIAS * (TRACK_TOTAL_LENGTH_CM - dist_cm) / T;
    }

    return bias;
}

/**
 * @brief  赛道分段速度规划 — 直道快 + 弯道慢
 *
 * 【原理】
 *   R=50cm 弯道在 35cm/s 下离心力大，降速到 CURVE_SPEED_FACTOR×TASK2_SPEED
 *   后离心力降低约 50%, PID 修正压力大幅减小。
 *
 * @param  dist_cm  累计行驶距离 (cm)
 * @return 目标速度 (cm/s)
 */
static float track_segment_speed(float dist_cm)
{
    /* 弯道段: 降速保证稳定 */
    if ((dist_cm >= SEG_AB_STRAIGHT_END_CM && dist_cm < SEG_BC_CURVE_END_CM) ||
        (dist_cm >= SEG_CD_STRAIGHT_END_CM && dist_cm < TRACK_TOTAL_LENGTH_CM)) {
        return TASK2_SPEED_CM_S * CURVE_SPEED_FACTOR;
    }
    /* 直道段: 全速 */
    return TASK2_SPEED_CM_S;
}

/* ============================================================================
 *  ModeInterface 实现
 * ============================================================================ */

static void init(void)
{
    char buf[32];

    /* 初始化速度控制器 (使用 §5 默认 PID 参数) */
    int16_t dyn_pwm = (int16_t)(ROBOT_PWM_OFFSET
        + ROBOT_PWM_SLOPE * TASK2_SPEED_CM_S);
    Speed_Init(&g_speed_ctrl, dyn_pwm);
    Speed_SetTarget(&g_speed_ctrl, TASK2_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);

    /* 初始化转向控制器 */
    Steer_Init(&g_steer_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 1);

    /* 状态初始化 */
    g_phase               = PHASE_ACCEL;
    g_total_dist_cm       = 0.0f;
    g_speed_cm_s          = 0.0f;
    g_target_speed        = TASK2_SPEED_CM_S;
    g_cross_detected      = 0;
    g_stop_line_confirmed = 0;
    g_stop_dist_error     = 0.0f;

    g_task_start_ms = g_sys_time_ms;

    /* LCD 显示 */
    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M2:H-Task2 LAP", BLACK, WHITE);
    snprintf(buf, 32, "T:<=20s  V:%dcm/s", (int)TASK2_SPEED_CM_S);
    LCD_ShowString(0, 16, buf, BLACK, WHITE);
    snprintf(buf, 32, "Track: 614cm V:%d", (int)TASK2_SPEED_CM_S);
    LCD_ShowString(0, 32, buf, BLACK, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=STOP     ", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    float dist_this_cycle;
    float steer_diff;
    float left_target, right_target;
    int16_t pwm_a, pwm_b;

    /* ---- 1. 编码器里程累计 + 速度估算 ----
     * 编码器脉冲由 main.c 每 10ms 原子捕获到 g_enc_left/right_delta。
     * 距离转换: pulses × 0.517mm/pulse × 0.1 = cm */
    {
        float dist_l = (float)g_enc_left_delta * ROBOT_MM_PER_PULSE * 0.1f;
        float dist_r = (float)g_enc_right_delta * ROBOT_MM_PER_PULSE * 0.1f;
        dist_this_cycle = (dist_l + dist_r) * 0.5f;
        g_total_dist_cm += dist_this_cycle;

        /* 同步更新 SpeedController 的距离 (毫米) */
        Speed_UpdateEncoders(&g_speed_ctrl,
            g_enc_left_delta, g_enc_right_delta, 1, 1);

        if (dt > 0.001f) {
            g_speed_cm_s = dist_this_cycle / dt;
        }
    }

    /* ---- 2. A 点交叉检测 (灰度全黑 → 十字交叉/启停线) ----
     * 阈值说明:
     *   ≥4 路同时见黑: 正常巡线约 2-3 路见黑，启停线覆盖所有传感器。
     *   调小到 3 更灵敏但可能误触发，调大到 5 更保守。
     *   >50cm: 防止起跑时立即检测到 A 点 (起跑线就是 A 点) */
    if (g_gs_line_count >= STOP_LINE_CHANNEL_THRESHOLD
        && g_total_dist_cm > START_GUARD_DIST_CM) {
        g_stop_line_confirmed++;
        if (g_stop_line_confirmed >= 3) {  /* 连续 3 次确认 (30ms) */
            g_cross_detected = 1;
        }
    } else {
        g_stop_line_confirmed = 0;
    }

    /* ---- 3. 速度规划 (梯形曲线) ----
     * ACCEL:   半速起步, 防止全速打滑
     * AB/CD:   直道全速 TASK2_SPEED_CM_S (35cm/s)
     * BC/DA:   弯道降速 TASK2_SPEED × CURVE_SPEED_FACTOR (24.5cm/s)
     * DECEL:   检测到 A 点 + 接近一圈总长 → 减速到 MIN_END_SPEED
     * STOP:    剩余距离 < 硬刹车距 → 直接刹停 */
    if (g_cross_detected && g_total_dist_cm > TRACK_TOTAL_LENGTH_CM - DECEL_TRIGGER_MARGIN_CM) {
        g_phase = PHASE_DECEL;
        float remaining = TRACK_TOTAL_LENGTH_CM - g_total_dist_cm;
        if (remaining < ROBOT_HARD_BRAKE_DIST_MM * 0.1f) {
            g_phase = PHASE_STOP;
        }
    }

    switch (g_phase) {
        case PHASE_ACCEL:
            g_target_speed = TASK2_SPEED_CM_S * 0.5f;
            if (g_speed_cm_s > TASK2_SPEED_CM_S * 0.4f) {
                g_phase = PHASE_AB;
            }
            break;
        case PHASE_AB:
            g_target_speed = track_segment_speed(g_total_dist_cm);
            if (g_total_dist_cm >= SEG_AB_STRAIGHT_END_CM) {
                g_phase = PHASE_BC;
            }
            break;
        case PHASE_BC:
            g_target_speed = track_segment_speed(g_total_dist_cm);
            if (g_total_dist_cm >= SEG_BC_CURVE_END_CM) {
                g_phase = PHASE_CD;
            }
            break;
        case PHASE_CD:
            g_target_speed = track_segment_speed(g_total_dist_cm);
            if (g_total_dist_cm >= SEG_CD_STRAIGHT_END_CM) {
                g_phase = PHASE_DA;
            }
            break;
        case PHASE_DA:
            g_target_speed = track_segment_speed(g_total_dist_cm);
            break;  /* 等待启停线检测触发 DECEL */
        case PHASE_DECEL:
            /* 线性降速到末速度 */
            {
                float remaining = TRACK_TOTAL_LENGTH_CM - g_total_dist_cm;
                if (remaining > 0) {
                    /* v = sqrt(2 × a × d) 的简化线性近似 */
                    float ratio = remaining / DECEL_TRIGGER_MARGIN_CM;
                    if (ratio > 1.0f) ratio = 1.0f;
                    g_target_speed = ROBOT_MIN_END_SPEED_CM_S
                        + (TASK2_SPEED_CM_S * CURVE_SPEED_FACTOR - ROBOT_MIN_END_SPEED_CM_S) * ratio;
                } else {
                    g_target_speed = 0.0f;
                    g_phase = PHASE_STOP;
                }
            }
            break;
        case PHASE_STOP:
        default:
            g_target_speed = 0.0f;
            break;
    }

    /* ---- 4. 巡线转向 (PID + 弯道前馈) ----
     * steer_diff = PID输出 + 赛道分段前馈偏置
     *   - 直道: 偏置=0, 全速 35cm/s, 纯 PID 巡线
     *   - 弯道出入口: 偏置渐变 (15cm 过渡区), 消除顿挫
     *   - 弯道中央: 偏置=+200mm/s (91% 补偿) + 降速 25cm/s, PID 微调
     * steer_diff 单位 mm/s, 正值=左轮加速/右轮减速=车右转回线 */
    steer_diff = Steer_Compute(&g_steer_ctrl,
        g_gs_position, g_gs_line_detected, dt)
        + track_curve_bias(g_total_dist_cm);

    /* ---- 5. 差速分配 ----
     * 左轮 = 目标速度 + 差速/2, 右轮 = 目标速度 - 差速/2
     * 最低限幅 3cm/s: 防止单轮停转导致原地打转 */
    left_target  = g_target_speed + steer_diff * 0.05f;
    right_target = g_target_speed - steer_diff * 0.05f;
    if (left_target  < 3.0f) left_target  = 3.0f;
    if (right_target < 3.0f) right_target = 3.0f;

    /* ---- 6. 速度 PID (内环) ----
     * 使用 SpeedController 的 Differential 模式实现双轮差速 */
    Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);

    /* 动态 BASE_PWM — 跟随目标速度变化 */
    {
        int16_t cur_pwm = (int16_t)(ROBOT_PWM_OFFSET
            + ROBOT_PWM_SLOPE * g_target_speed);
        g_speed_ctrl.left.base_pwm  = cur_pwm;
        g_speed_ctrl.right.base_pwm = cur_pwm;
    }

    /* ---- 7. 驱动电机 ---- */
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);
    if (!g_emergency_stop && g_phase != PHASE_STOP) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    } else {
        Motor_Stop();
        g_pwm_left  = 0;
        g_pwm_right = 0;
    }

    /* ---- 8. LCD 刷新 (5Hz, 每 200ms) ----
     * 显示: 已用时间 | 累计距离 | 当前速度 | 阶段 | 灰度可视化 */
    {
        static uint8_t refresh_cnt = 0;
        refresh_cnt++;
        if (refresh_cnt >= 20) {
            refresh_cnt = 0;
            uint32_t elapsed = g_sys_time_ms - g_task_start_ms;

            /* 行1: 时间 */
            snprintf(buf, 32, "Time: %d.%02ds  ",
                (int)(elapsed / 1000), (int)((elapsed % 1000) / 10));
            LCD_ShowString(0, 48, buf, BLACK, WHITE);

            /* 行2: 距离 */
            snprintf(buf, 32, "Dist: %d / %dcm",
                (int)g_total_dist_cm, (int)TRACK_TOTAL_LENGTH_CM);
            LCD_ShowString(0, 64, buf, BLACK, WHITE);

            /* 行3: 速度 + 阶段 */
            const char *phase_str;
            switch (g_phase) {
                case PHASE_ACCEL: phase_str = "ACCEL"; break;
                case PHASE_AB:    phase_str = "AB-> "; break;
                case PHASE_BC:    phase_str = "BC~ "; break;
                case PHASE_CD:    phase_str = "CD-> "; break;
                case PHASE_DA:    phase_str = "DA~ "; break;
                case PHASE_DECEL: phase_str = "DECEL"; break;
                case PHASE_STOP:  phase_str = "STOP "; break;
                default:          phase_str = "?????"; break;
            }
            snprintf(buf, 32, "%s Spd:%d/%d   ",
                phase_str, (int)g_speed_cm_s, (int)g_target_speed);
            LCD_ShowString(0, 80, buf, BLACK, WHITE);

            /* 行4: 灰度可视化 */
            char gs_buf[9];
            Grayscale_Visualize(g_gs_values, gs_buf);
            snprintf(buf, 32, "GS:%s Pos:%+4d ", gs_buf, (int)g_gs_position);
            LCD_ShowString(0, 96, buf, BLACK, WHITE);
        }
    }
}

static uint8_t is_done(void)
{
    /* 停车阶段完成 */
    if (g_phase == PHASE_STOP) {
        g_lap_time_ms = g_sys_time_ms - g_task_start_ms;
        /* 停车误差 = 实际距离 - 理论总长 */
        g_stop_dist_error = g_total_dist_cm - TRACK_TOTAL_LENGTH_CM;
        if (g_stop_dist_error < 0) g_stop_dist_error = -g_stop_dist_error;
        return 1;
    }

    /* 超时保护: TASK2_TIMEOUT_S (默认 30s) */
    if (g_sys_time_ms - g_task_start_ms > (uint32_t)(TASK2_TIMEOUT_S * 1000)) {
        return 1;
    }

    return 0;
}

static void stop(void)
{
    Speed_Stop(&g_speed_ctrl);
    Steer_SetEnabled(&g_steer_ctrl, 0);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;

    /* LCD 显示结果 */
    char buf[32];
    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M2:H-Task2 DONE", GREEN, WHITE);

    snprintf(buf, 32, "Time: %d.%02ds",
        (int)(g_lap_time_ms / 1000), (int)((g_lap_time_ms % 1000) / 10));
    LCD_ShowString(0, 24, buf, BLACK, WHITE);

    snprintf(buf, 32, "Dist: %d / %dcm",
        (int)g_total_dist_cm, (int)TRACK_TOTAL_LENGTH_CM);
    LCD_ShowString(0, 48, buf, BLACK, WHITE);

    snprintf(buf, 32, "Stop err: %.1fcm",
        g_stop_dist_error);
    LCD_ShowString(0, 72, buf,
        (g_stop_dist_error <= TASK2_STOP_TOLERANCE_CM) ? GREEN : RED, WHITE);

    /* 超时判定 */
    if (g_lap_time_ms > (uint32_t)(TASK2_MAX_TIME_S * 1000)) {
        LCD_ShowString(0, 96, "TIME OVER!", RED, WHITE);
    } else if (g_stop_dist_error <= TASK2_STOP_TOLERANCE_CM) {
        LCD_ShowString(0, 96, "PASS! <=20s <=2cm", GREEN, WHITE);
    } else {
        LCD_ShowString(0, 96, "FAIL: stop >2cm", RED, WHITE);
    }
}

const ModeInterface mode_line_track = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M2:H-Task2 LAP",
};
