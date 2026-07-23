/**
 * @file    motion.c
 * @brief   小车运动控制模块实现（编码器反馈 + PID 闭环 + 状态机调度）
 *
 * 【控制架构】
 *
 *   目标速度(pulses/10ms) ──→ PID ──→ PWM ──→ 电机 ──→ 编码器
 *                                ↑                          │
 *                                └── 实际速度(pulses/10ms) ←─┘
 *
 *   目标位置(pulses) ──→ 累计脉冲比较 ──→ 加减速/停止
 *
 * 【PID 速度环说明】
 *   - 设定值: 目标脉冲数/控制周期（如 18 pulses/10ms → ~330 RPM）
 *   - 反馈值: encoder delta_pulses（过去 10ms 的实际脉冲数）
 *   - 输出值: PWM 占空比 (0~999)
 *   - 方向由运动类型单独设置，PID 只管速度幅值
 *
 * 【位置环说明】
 *   - 累计编码器脉冲 → 与目标脉冲比较 → 判断是否到达
 *   - 接近目标时自动减速（让小车准确停在目标位置）
 */

#include "motion.h"
#include "encoder.h"
#include "delay.h"
#include <math.h>    /* fabsf */
#include <stdlib.h>  /* abs */

/* ============================================================================
 *  全局运动控制器
 * ============================================================================
 */
Motion_Ctrl_t g_motion;

/* ============================================================================
 *  内部辅助宏
 * ============================================================================
 */

/** 默认加减速时间 (ms) */
#define DEFAULT_RAMP_MS     300

/** 主控制周期 (ms)，与 Motion_Update 调用频率一致 */
#define CTRL_PERIOD_MS      10

/** 最低有效 PWM（低于此值电机可能不转，取决于电池电压和负载） */
#define MIN_EFFECTIVE_PWM   80

/** 减速起始裕量（剩余脉冲低于此比例时进入减速阶段） */
#define DECEL_RATIO         0.25f

/* ============================================================================
 *  内部函数声明
 * ============================================================================
 */
static uint32_t _calc_pwm_from_pid(PID_Controller_t *pid,
                                   float target_pulses, float actual_pulses);
static void _set_motor_output(uint32_t pwm_a, uint32_t pwm_b,
                              uint8_t dir_a, uint8_t dir_b);
static uint32_t _calc_decel_point(int32_t total_pulses, uint32_t target_speed);

/* ============================================================================
 *  Motion_Init() — 模块初始化
 * ============================================================================
 * 初始化左右轮 PID 控制器，设置为适合 MG310 的速度环参数。
 *
 * 【初始 PID 值说明】
 *   Kp=3.0: 每差 1 pulse/10ms，PWM 调整 3。10 个脉冲误差 → 30 PWM 调整
 *   Ki=0.3: 缓慢消除稳态误差（积分不能太大，否则超调）
 *   Kd=0.5: 轻微抑制超调（微分太大噪声放大）
 *   输出范围: [MIN_EFFECTIVE_PWM, PWM_MAX] = [80, 999]
 *
 *   这些是保守起步值，实际需要上板调参。
 */
void Motion_Init(void)
{
    g_motion.type     = MOTION_IDLE;
    g_motion.phase    = PHASE_DONE;
    g_motion.is_done  = true;

    /* 初始化左轮 PID（电机A） */
    PID_Init(&g_motion.pid_left,
             3.0f, 0.3f, 0.5f,                  /* Kp, Ki, Kd */
             (float)MIN_EFFECTIVE_PWM,           /* out_min: 低于 80 电机不转 */
             (float)PWM_MAX);                    /* out_max: 999 */

    /* 初始化右轮 PID（电机B） */
    PID_Init(&g_motion.pid_right,
             3.0f, 0.3f, 0.5f,
             (float)MIN_EFFECTIVE_PWM,
             (float)PWM_MAX);
}

/* ============================================================================
 *  Motion_Update() — 主状态机（每 10ms 由 main 调用一次）
 * ============================================================================
 *
 *  状态机转换图:
 *
 *   IDLE ──→ ACCEL ──→ CRUISE ──→ DECEL ──→ DONE ──→ IDLE
 *    │                                    │
 *    └──────────── 紧急停止 ──────────────┘
 *
 *   ACCEL:  从当前速度线性加速到巡航速度
 *   CRUISE: PID 稳速，监测距离/时间到达则跳 DECEL
 *   DECEL:  线性减速到 0，抵达目标后跳 DONE
 *   DONE:   停止电机，设置 is_done=true
 *
 * @param  dt_ms  距离上次调用的时间，固定 10ms
 */
void Motion_Update(uint32_t dt_ms)
{
    int32_t  cur_pulses_a, cur_pulses_b;
    int32_t  traveled_a, traveled_b;
    int32_t  remaining_a, remaining_b;
    uint32_t base_pwm_a, base_pwm_b;
    uint32_t out_pwm_a, out_pwm_b;
    uint8_t  dir_a, dir_b;
    float    target_rate_a, target_rate_b;
    float    actual_rate_a, actual_rate_b;

    /* 空闲/完成状态不处理 */
    if (g_motion.type == MOTION_IDLE || g_motion.is_done) {
        return;
    }

    /* 紧急停止直接返回 */
    if (g_motion.type == MOTION_STOP) {
        Motor_Stop();
        g_motion.is_done = true;
        g_motion.type    = MOTION_IDLE;
        return;
    }

    /* ---- 步骤1: 读取编码器 ---- */
    Encoder_UpdateSpeed(dt_ms);
    cur_pulses_a  = Encoder_GetPulsesA();
    cur_pulses_b  = Encoder_GetPulsesB();
    traveled_a    = cur_pulses_a - g_motion.start_pulses_a;
    traveled_b    = cur_pulses_b - g_motion.start_pulses_b;
    /* 使用绝对值做距离比较（方向信息在符号中单独处理） */
    remaining_a   = abs(g_motion.target_pulses_a) - abs(traveled_a);
    remaining_b   = abs(g_motion.target_pulses_b) - abs(traveled_b);

    g_motion.elapsed_ms += dt_ms;

    /* ---- 步骤2: 子阶段处理 ---- */

    switch (g_motion.phase) {
    case PHASE_ACCEL:
    {
        /* 计算当前应达到的速度（线性加速） */
        float ratio = (float)g_motion.elapsed_ms
                      / (float)g_motion.ramp_time_ms;
        if (ratio > 1.0f) ratio = 1.0f;

        base_pwm_a = (uint32_t)((float)g_motion.target_speed_a * ratio);
        base_pwm_b = (uint32_t)((float)g_motion.target_speed_b * ratio);
        if (base_pwm_a < MIN_EFFECTIVE_PWM && ratio > 0.05f)
            base_pwm_a = MIN_EFFECTIVE_PWM;
        if (base_pwm_b < MIN_EFFECTIVE_PWM && ratio > 0.05f)
            base_pwm_b = MIN_EFFECTIVE_PWM;

        /* 加速完成 → 进入巡航 */
        if (ratio >= 1.0f) {
            g_motion.phase          = PHASE_CRUISE;
            g_motion.phase_start_ms = g_motion.elapsed_ms;
            base_pwm_a = g_motion.target_speed_a;
            base_pwm_b = g_motion.target_speed_b;
        }
        break;
    }

    case PHASE_CRUISE:
    {
        base_pwm_a = g_motion.target_speed_a;
        base_pwm_b = g_motion.target_speed_b;

        /* 判断是否该进入减速阶段 */
        if (g_motion.cruise_time_ms > 0) {
            /* 时间模式：巡航时间到 → 减速 */
            uint32_t cruise_elapsed = g_motion.elapsed_ms
                                      - g_motion.phase_start_ms;
            if (cruise_elapsed >= g_motion.cruise_time_ms) {
                g_motion.phase = PHASE_DECEL;
            }
        } else if (abs(g_motion.target_pulses_a) > 0 || abs(g_motion.target_pulses_b) > 0) {
            /* 距离模式：剩余距离 < 减速阈值 → 减速 */
            int32_t decel_a = _calc_decel_point(abs(g_motion.target_pulses_a),
                                                g_motion.target_speed_a);
            int32_t decel_b = _calc_decel_point(abs(g_motion.target_pulses_b),
                                                g_motion.target_speed_b);
            if (remaining_a <= decel_a || remaining_b <= decel_b) {
                g_motion.phase = PHASE_DECEL;
            }
        }
        /* 如果 cruise_time_ms=0 且 target_pulses=0，
           则一直巡航直到外部停止（const_speed 模式） */
        break;
    }

    case PHASE_DECEL:
    {
        /* 计算减速速度（线性） */
        int32_t  max_remain;
        uint32_t decel_elapsed;
        float    ratio;

        /* 以剩余脉冲多的那侧为基准 */
        max_remain = (remaining_a > remaining_b) ? remaining_a : remaining_b;
        if (max_remain < 0) max_remain = 0;

        /* 减速阶段的总脉冲预算 */
        int32_t decel_budget_a = _calc_decel_point(
            abs(g_motion.target_pulses_a), g_motion.target_speed_a);
        int32_t decel_budget_b = _calc_decel_point(
            abs(g_motion.target_pulses_b), g_motion.target_speed_b);

        if (decel_budget_a > 0 && remaining_a > 0) {
            ratio = (float)remaining_a / (float)decel_budget_a;
            if (ratio > 1.0f) ratio = 1.0f;
            base_pwm_a = (uint32_t)((float)g_motion.target_speed_a * ratio);
        } else {
            base_pwm_a = 0;
        }

        if (decel_budget_b > 0 && remaining_b > 0) {
            ratio = (float)remaining_b / (float)decel_budget_b;
            if (ratio > 1.0f) ratio = 1.0f;
            base_pwm_b = (uint32_t)((float)g_motion.target_speed_b * ratio);
        } else {
            base_pwm_b = 0;
        }

        /* 接近停止点: 速度很低时直接停 */
        if (remaining_a <= 3 && remaining_b <= 3) {
            base_pwm_a = 0;
            base_pwm_b = 0;
        }

        /* 完全到达 → 完成 */
        if (remaining_a <= 0 && remaining_b <= 0) {
            g_motion.phase   = PHASE_DONE;
            g_motion.is_done = true;
            Motor_Stop();
            return;
        }

        /* 最低有效速度（太慢电机转不动，直接停靠惯性滑过去） */
        if (base_pwm_a < MIN_EFFECTIVE_PWM && base_pwm_a > 0) {
            base_pwm_a = (remaining_a > 10) ? MIN_EFFECTIVE_PWM : 0;
        }
        if (base_pwm_b < MIN_EFFECTIVE_PWM && base_pwm_b > 0) {
            base_pwm_b = (remaining_b > 10) ? MIN_EFFECTIVE_PWM : 0;
        }
        break;
    }

    case PHASE_DONE:
    default:
        Motor_Stop();
        g_motion.is_done = true;
        g_motion.type    = MOTION_IDLE;
        return;
    }

    /* ---- 步骤3: 按运动类型确定方向 ---- */
    dir_a = MOTOR_DIR_FWD;
    dir_b = MOTOR_DIR_FWD;

    switch (g_motion.type) {
    case MOTION_TURN_90:
    case MOTION_U_TURN:
        /* 原地转向: 左轮反转 + 右轮正转 (左转)
         *           左轮正转 + 右轮反转 (右转)
         * 方向由 target_pulses 的符号决定 */
        if (g_motion.target_pulses_a < 0)
            dir_a = MOTOR_DIR_REV;
        else
            dir_a = MOTOR_DIR_FWD;

        if (g_motion.target_pulses_b < 0)
            dir_b = MOTOR_DIR_REV;
        else
            dir_b = MOTOR_DIR_FWD;
        break;

    case MOTION_STRAIGHT:
    case MOTION_ARC:
    case MOTION_VAR_SPEED:
    case MOTION_CONST_SPEED:
    default:
        /* 前进/后退: 用 target_pulses 符号 */
        if (g_motion.target_pulses_a < 0)
            dir_a = MOTOR_DIR_REV;
        if (g_motion.target_pulses_b < 0)
            dir_b = MOTOR_DIR_REV;
        break;
    }

    /* ---- 步骤4: PID 速度闭环微调 ---- */
    target_rate_a = (float)g_motion.target_speed_a
                    * (ENCODER_PPR / 100.0f);  /* 换算为 pulses/10ms 量级 */
    target_rate_b = (float)g_motion.target_speed_b
                    * (ENCODER_PPR / 100.0f);

    /* 实际缩放: 将目标 PWM 映射为等效 pulses/10ms
     * @max_speed=999 → max_pulses≈18 (full speed ~330RPM)
     * 所以: target_rate = target_pwm * 18/999 */
    target_rate_a = target_rate_a * 0.018f;
    target_rate_b = target_rate_b * 0.018f;

    actual_rate_a = (float)abs(g_encoder_a.delta_pulses);
    actual_rate_b = (float)abs(g_encoder_b.delta_pulses);

    /* PID 计算（在 base_pwm 基础上微调） */
    {
        float pid_a = PID_Compute(&g_motion.pid_left,
                                  target_rate_a, actual_rate_a);
        float pid_b = PID_Compute(&g_motion.pid_right,
                                  target_rate_b, actual_rate_b);

        /* PID 输出直接作为 PWM 值，叠加到 base 上做微调 */
        out_pwm_a = (uint32_t)(pid_a);
        out_pwm_b = (uint32_t)(pid_b);
    }

    /* 输出限幅 */
    if (out_pwm_a > PWM_MAX) out_pwm_a = PWM_MAX;
    if (out_pwm_b > PWM_MAX) out_pwm_b = PWM_MAX;

    /* 如果 base_pwm 是 0，强制输出 0（停止） */
    if (base_pwm_a == 0) out_pwm_a = 0;
    if (base_pwm_b == 0) out_pwm_b = 0;

    /* ---- 步骤5: 输出到电机 ---- */
    _set_motor_output(out_pwm_a, out_pwm_b, dir_a, dir_b);
}

/* ============================================================================
 *  Motion_IsDone() — 查询运动完成状态
 * ============================================================================
 */
bool Motion_IsDone(void)
{
    return g_motion.is_done;
}

/* ============================================================================
 *  Motion_EmergencyStop() — 紧急停止
 * ============================================================================
 */
void Motion_EmergencyStop(void)
{
    g_motion.type    = MOTION_STOP;
    g_motion.is_done = true;
    Motor_Stop();
    PID_Reset(&g_motion.pid_left);
    PID_Reset(&g_motion.pid_right);
}

/* ============================================================================
 *  运动原语实现
 * ============================================================================
 */

/**
 * @brief  直线行驶
 *
 * 【运动流程】
 *   ACCEL: 0 → target_speed (ramp_ms)
 *   CRUISE: target_speed 匀速，编码器累计脉冲
 *   DECEL: target_speed → 0，在到达目标脉冲数时刚好停止
 *
 * 左右轮目标脉冲数相同（都等于目标距离换算的脉冲数），
 * PID 会在巡航阶段自动修正左右速度不一致导致的跑偏。
 */
void Motion_StartStraight(float distance_mm, uint32_t speed, uint32_t ramp_ms)
{
    int32_t target_pulses;

    if (ramp_ms == 0) ramp_ms = DEFAULT_RAMP_MS;
    if (speed > PWM_MAX) speed = PWM_MAX;
    if (speed < MIN_EFFECTIVE_PWM) speed = MIN_EFFECTIVE_PWM;

    target_pulses = Encoder_MMToPulses(distance_mm);

    /* 重置编码器计数起点 */
    g_motion.start_pulses_a = Encoder_GetPulsesA();
    g_motion.start_pulses_b = Encoder_GetPulsesB();

    g_motion.type           = MOTION_STRAIGHT;
    g_motion.phase          = PHASE_ACCEL;
    g_motion.is_done        = false;
    g_motion.elapsed_ms     = 0;
    g_motion.phase_start_ms = 0;

    g_motion.target_pulses_a  = abs(target_pulses);
    g_motion.target_pulses_b  = abs(target_pulses);
    g_motion.target_speed_a   = speed;
    g_motion.target_speed_b   = speed;
    g_motion.cruise_time_ms   = 0;      /* 距离模式 */
    g_motion.ramp_time_ms     = ramp_ms;

    PID_Reset(&g_motion.pid_left);
    PID_Reset(&g_motion.pid_right);
}

/**
 * @brief  直角转弯（90° 原地旋转）
 *
 * 【角度→脉冲换算】
 *   原地旋转: 每个轮子走的弧长 = π × (轮距/2) × (角度/360)
 *   弧长 = 3.14159 × 120mm × (90/360) = 94.25mm
 *   脉冲数 = 94.25mm / 0.423mm = 222.8 ≈ 223 脉冲
 */
void Motion_StartTurn90(Motion_Dir_t dir, uint32_t speed)
{
    float arc_mm;
    int32_t pulses;

    if (speed == 0) speed = 500;
    if (speed > PWM_MAX) speed = PWM_MAX;

    /* 每个轮子需要走的弧长 */
    arc_mm = 3.14159f * (TRACK_WIDTH_MM / 2.0f) * (90.0f / 360.0f);
    pulses = Encoder_MMToPulses(arc_mm);

    g_motion.start_pulses_a = Encoder_GetPulsesA();
    g_motion.start_pulses_b = Encoder_GetPulsesB();

    g_motion.type           = MOTION_TURN_90;
    g_motion.phase          = PHASE_ACCEL;
    g_motion.is_done        = false;
    g_motion.elapsed_ms     = 0;
    g_motion.phase_start_ms = 0;

    if (dir == DIR_LEFT) {
        /* 左转: 左轮 REV(-), 右轮 FWD(+) → 车体逆时针
         * 用正负号编码方向: 负=REV, 正=FWD */
        g_motion.target_pulses_a = -pulses;
        g_motion.target_pulses_b =  pulses;
    } else {
        /* 右转: 左轮 FWD(+), 右轮 REV(-) → 车体顺时针 */
        g_motion.target_pulses_a =  pulses;
        g_motion.target_pulses_b = -pulses;
    }

    g_motion.target_speed_a  = speed;
    g_motion.target_speed_b  = speed;
    g_motion.cruise_time_ms  = 0;
    g_motion.ramp_time_ms    = DEFAULT_RAMP_MS / 2;  /* 转向加减速更快 */

    PID_Reset(&g_motion.pid_left);
    PID_Reset(&g_motion.pid_right);
}

/**
 * @brief  圆弧行驶
 *
 * 【差速原理】
 *   设转弯半径为 R，轮距为 T，外轮速度为 V_out
 *   外轮路径长度 = θ × (R + T/2)
 *   内轮路径长度 = θ × (R - T/2)
 *   内外轮速度比: V_in / V_out = (R - T/2) / (R + T/2)
 *
 *   例如 R=300mm, T=240mm:
 *     V_in/V_out = (300-120)/(300+120) = 180/420 = 0.429
 *     如果外轮速度为 600，内轮速度为 257
 */
void Motion_StartArc(float radius_mm, float angle_deg, uint32_t speed)
{
    float ratio;
    uint32_t speed_outer, speed_inner;
    float arc_outer_mm, arc_inner_mm;

    if (speed > PWM_MAX) speed = PWM_MAX;
    if (speed < MIN_EFFECTIVE_PWM) speed = MIN_EFFECTIVE_PWM + 50;

    speed_outer = speed;

    /* 内轮/外轮速度比 */
    if (radius_mm > 0) {
        /* 左转: 左轮=内轮, 右轮=外轮 */
        ratio = (radius_mm - TRACK_WIDTH_MM / 2.0f)
                / (radius_mm + TRACK_WIDTH_MM / 2.0f);
        if (ratio < 0.1f) ratio = 0.1f;  /* 防止内轮太慢 */
        speed_inner = (uint32_t)((float)speed_outer * ratio);
        if (speed_inner < MIN_EFFECTIVE_PWM) speed_inner = MIN_EFFECTIVE_PWM;

        g_motion.target_speed_a = speed_inner;   /* 左轮=内轮=慢 */
        g_motion.target_speed_b = speed_outer;   /* 右轮=外轮=快 */
    } else {
        /* 右转: 左轮=外轮, 右轮=内轮 */
        float r = -radius_mm;
        ratio = (r - TRACK_WIDTH_MM / 2.0f)
                / (r + TRACK_WIDTH_MM / 2.0f);
        if (ratio < 0.1f) ratio = 0.1f;
        speed_inner = (uint32_t)((float)speed_outer * ratio);
        if (speed_inner < MIN_EFFECTIVE_PWM) speed_inner = MIN_EFFECTIVE_PWM;

        g_motion.target_speed_a = speed_outer;   /* 左轮=外轮=快 */
        g_motion.target_speed_b = speed_inner;   /* 右轮=内轮=慢 */
    }

    /* 外轮弧长 = θ × (R + T/2) → 转换为脉冲 */
    arc_outer_mm = (angle_deg / 360.0f) * 2.0f * 3.14159f
                   * (fabsf(radius_mm) + TRACK_WIDTH_MM / 2.0f);
    arc_inner_mm = (angle_deg / 360.0f) * 2.0f * 3.14159f
                   * (fabsf(radius_mm) - TRACK_WIDTH_MM / 2.0f);
    if (arc_inner_mm < 0) arc_inner_mm = 0;

    if (radius_mm > 0) {
        g_motion.target_pulses_a = Encoder_MMToPulses(arc_inner_mm);
        g_motion.target_pulses_b = Encoder_MMToPulses(arc_outer_mm);
    } else {
        g_motion.target_pulses_a = Encoder_MMToPulses(arc_outer_mm);
        g_motion.target_pulses_b = Encoder_MMToPulses(arc_inner_mm);
    }

    g_motion.start_pulses_a = Encoder_GetPulsesA();
    g_motion.start_pulses_b = Encoder_GetPulsesB();

    g_motion.type           = MOTION_ARC;
    g_motion.phase          = PHASE_ACCEL;
    g_motion.is_done        = false;
    g_motion.elapsed_ms     = 0;
    g_motion.phase_start_ms = 0;
    g_motion.cruise_time_ms = 0;
    g_motion.ramp_time_ms   = DEFAULT_RAMP_MS;

    PID_Reset(&g_motion.pid_left);
    PID_Reset(&g_motion.pid_right);
}

/**
 * @brief  匀速行驶（定速巡航，时间控制）
 */
void Motion_StartConstSpeed(uint32_t speed_a, uint32_t speed_b, uint32_t time_ms)
{
    if (speed_a > PWM_MAX) speed_a = PWM_MAX;
    if (speed_b > PWM_MAX) speed_b = PWM_MAX;

    g_motion.start_pulses_a = Encoder_GetPulsesA();
    g_motion.start_pulses_b = Encoder_GetPulsesB();

    g_motion.type           = MOTION_CONST_SPEED;
    g_motion.phase          = PHASE_CRUISE;  /* 直接进入巡航，无加减速 */
    g_motion.is_done        = false;
    g_motion.elapsed_ms     = 0;
    g_motion.phase_start_ms = 0;

    g_motion.target_speed_a  = speed_a;
    g_motion.target_speed_b  = speed_b;
    g_motion.cruise_time_ms  = time_ms;
    g_motion.ramp_time_ms    = 0;     /* 不用加速阶段 */
    g_motion.target_pulses_a = 0;     /* 时间模式，不限距离 */
    g_motion.target_pulses_b = 0;

    PID_Reset(&g_motion.pid_left);
    PID_Reset(&g_motion.pid_right);
}

/**
 * @brief  变加速变减速直线行驶
 *
 * 速度曲线:
 *   speed_start ──加速(accel_time_ms)──→ speed_peak ──匀速──→
 *   speed_peak ──减速(decel_time_ms)──→ speed_end
 *
 * 全程用编码器累计脉冲做距离跟踪。
 */
void Motion_StartVarSpeed(float distance_mm,
                          uint32_t speed_start, uint32_t speed_peak,
                          uint32_t speed_end,
                          uint32_t accel_time_ms, uint32_t decel_time_ms)
{
    if (speed_peak > PWM_MAX) speed_peak = PWM_MAX;
    if (speed_start < MIN_EFFECTIVE_PWM) speed_start = MIN_EFFECTIVE_PWM;
    if (speed_end < MIN_EFFECTIVE_PWM) speed_end = MIN_EFFECTIVE_PWM;

    g_motion.start_pulses_a = Encoder_GetPulsesA();
    g_motion.start_pulses_b = Encoder_GetPulsesB();

    g_motion.type              = MOTION_VAR_SPEED;
    g_motion.phase             = PHASE_ACCEL;
    g_motion.is_done           = false;
    g_motion.elapsed_ms        = 0;
    g_motion.phase_start_ms    = 0;

    g_motion.target_pulses_a = Encoder_MMToPulses(distance_mm);
    g_motion.target_pulses_b = Encoder_MMToPulses(distance_mm);
    g_motion.target_speed_a  = speed_peak;
    g_motion.target_speed_b  = speed_peak;
    g_motion.cruise_time_ms  = 0;
    g_motion.ramp_time_ms    = accel_time_ms;

    g_motion.speed_start = speed_start;
    g_motion.speed_end   = speed_end;

    /* VAR_SPEED 模式下，ACCEL 和 DECEL 各自用独立的时间 */
    PID_Reset(&g_motion.pid_left);
    PID_Reset(&g_motion.pid_right);
}

/**
 * @brief  原地掉头（180°）
 */
void Motion_StartUTurn(Motion_Dir_t dir, uint32_t speed)
{
    float arc_mm;
    int32_t pulses;

    if (speed == 0) speed = 500;
    if (speed > PWM_MAX) speed = PWM_MAX;

    /* 180° 弧长 = 90° 弧长 × 2 */
    arc_mm = 3.14159f * (TRACK_WIDTH_MM / 2.0f) * (180.0f / 360.0f);
    pulses = Encoder_MMToPulses(arc_mm);

    g_motion.start_pulses_a = Encoder_GetPulsesA();
    g_motion.start_pulses_b = Encoder_GetPulsesB();

    g_motion.type           = MOTION_U_TURN;
    g_motion.phase          = PHASE_ACCEL;
    g_motion.is_done        = false;
    g_motion.elapsed_ms     = 0;
    g_motion.phase_start_ms = 0;

    g_motion.target_pulses_a = pulses;
    g_motion.target_pulses_b = pulses;
    g_motion.target_speed_a  = speed;
    g_motion.target_speed_b  = speed;
    g_motion.cruise_time_ms  = 0;
    g_motion.ramp_time_ms    = DEFAULT_RAMP_MS / 2;

    PID_Reset(&g_motion.pid_left);
    PID_Reset(&g_motion.pid_right);
}

/* ============================================================================
 *  内部辅助函数
 * ============================================================================
 */

/**
 * @brief  计算减速起始点（脉冲数）
 *
 * 减速距离 ≈ (current_speed / PWM_MAX) × 常数
 * 在减速阶段，从 target_speed 线性减到 0 的脉冲消耗约为:
 *   decel_pulses ≈ (speed / PWM_MAX) * MAX_PULSES_PER_SEC * (decel_time/1000) / 2
 *
 * 简化: 使用 DECEL_RATIO = 25%，即剩余 25% 距离时开始减速
 */
static uint32_t _calc_decel_point(int32_t total_pulses, uint32_t target_speed)
{
    /* 匀速段至少需要的脉冲缓冲:
     * 假设减速需要 DECEL_RATIO 的比例，至少 10 个脉冲 */
    int32_t min_pulses = (int32_t)((float)total_pulses * DECEL_RATIO);
    if (min_pulses < 10) min_pulses = 10;
    return (uint32_t)min_pulses;
}

/**
 * @brief  设置电机输出（封装 Motor_Set_Speed）
 */
static void _set_motor_output(uint32_t pwm_a, uint32_t pwm_b,
                              uint8_t dir_a, uint8_t dir_b)
{
    Motor_Set_Speed(pwm_a, pwm_b, dir_a, dir_b);
}
