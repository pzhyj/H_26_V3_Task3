/**
 * @file    motion_controller.c
 * @brief   运动控制器实现
 */

#include "motion_controller.h"
#include "../BSP/motor.h"
#include <math.h>

/* ---- 内部常量 ---- */
/** 转弯 P 增益 (cm/s per degree) — 角度偏差每度产生多少 cm/s 的转弯速度 */
#define TURN_KP              1.5f

/** 最小转弯速度 (cm/s) — 克服静摩擦, 即使偏差很小也要保证能转动 */
#define TURN_MIN_SPEED        1.5f

/** 最大转弯速度 (cm/s) — 防止高速转弯时打滑或过冲 */
#define TURN_MAX_SPEED       12.0f

/** 转弯减速区阈值 (度) — 偏差小于此值时比例减速, 防止惯性过冲
 *  例如: error=4°时 turn_spd = TURN_KP×4 × (4/10) = 40% 全速 */
#define TURN_DECEL_ZONE_DEG   10.0f

/** 转弯微分增益 — angular approach rate 抑制
 *  当偏差快速缩小时(接近目标), 主动降速防止过冲 */
#define TURN_KD               0.3f

/** 直行航向保持 P 增益 — 小幅度航向修正 */
#define HEADING_HOLD_KP      0.15f

/* ---- 内部工具 ---- */
static float clampf(float v, float lo, float hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

static float normalize180(float a)
{
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/* ---- 里程计更新 ---- */
static void _UpdateOdom(MotionController *mc,
    int32_t enc_l, int32_t enc_r)
{
    float dl = (float)enc_l * ENCODER_MM_PER_PULSE;
    float dr = (float)enc_r * ENCODER_MM_PER_PULSE;
    float dc = (dl + dr) * 0.5f;
    float dtheta = (dr - dl) / MOTION_TRACK_WIDTH_MM;  /* rad */

    mc->odom_theta_rad += dtheta;
    mc->odom_x_mm     += dc * cosf(mc->odom_theta_rad);
    mc->odom_y_mm     += dc * sinf(mc->odom_theta_rad);
    mc->odom_dist_mm  += fabsf(dc);
}

/* ============================================================================
 *  API 实现
 * ============================================================================ */

void Motion_Init(MotionController *mc)
{
    int16_t base_pwm = (int16_t)(MOTION_PWM_OFFSET
        + MOTION_PWM_SLOPE * 20.0f);  /* 默认 20cm/s 基准 */

    Speed_Init(&mc->speed, base_pwm);
    Heading_Init(&mc->heading);

    mc->cmd       = MOTION_IDLE;
    mc->done      = 0;

    mc->odom_x_mm      = 0.0f;
    mc->odom_y_mm      = 0.0f;
    mc->odom_theta_rad = 0.0f;
    mc->odom_dist_mm   = 0.0f;

    mc->target_dist_mm = 0.0f;
    mc->target_yaw_deg = 0.0f;
    mc->arc_radius_mm  = 0.0f;
    mc->cmd_speed      = 0.0f;

    mc->start_dist_mm      = 0.0f;
    mc->start_yaw_deg      = 0.0f;
    mc->start_theta_rad    = 0.0f;
    mc->total_yaw_delta_deg = 0.0f;
    mc->elapsed_s          = 0.0f;
    mc->current_speed      = 0.0f;
    mc->braking            = 0;
    mc->turn_stable_count  = 0;

    mc->motor_dir_a = MOTOR_DIR_FWD;
    mc->motor_dir_b = MOTOR_DIR_FWD;
}

/* ---- 启动指令 (非阻塞) ---- */

void Motion_GoStraight(MotionController *mc, float dist_cm, float speed_cm_s)
{
    Motion_Stop(mc);

    mc->cmd             = MOTION_GO_STRAIGHT;
    mc->target_dist_mm  = dist_cm * 10.0f;
    mc->cmd_speed       = fabsf(speed_cm_s);
    mc->start_dist_mm   = mc->odom_dist_mm;
    mc->start_yaw_deg   = 0.0f;  /* 由 Heading_Lock 设置 */
    mc->braking         = 0;
    mc->current_speed   = mc->cmd_speed;
    mc->elapsed_s       = 0.0f;

    /* 方向 */
    if (dist_cm >= 0) {
        mc->motor_dir_a = MOTOR_DIR_FWD;
        mc->motor_dir_b = MOTOR_DIR_FWD;
    } else {
        mc->motor_dir_a = MOTOR_DIR_REV;
        mc->motor_dir_b = MOTOR_DIR_REV;
    }
}

void Motion_TurnBy(MotionController *mc, float delta_deg)
{
    Motion_Stop(mc);

    /* 基于当前参考航向计算目标 (而非当前 yaw, 避免累积误差) */
    float target = normalize180(mc->heading.reference_yaw + delta_deg);
    mc->cmd            = MOTION_TURN_BY;
    mc->target_yaw_deg = target;
    mc->cmd_speed      = MOTION_DEFAULT_TURN_SPEED;
    mc->start_yaw_deg  = 0.0f;  /* 由外部 yaw 设置 */
    mc->elapsed_s      = 0.0f;

    Heading_SetTarget(&mc->heading, target);
    Heading_SetEnabled(&mc->heading, 1);
}

void Motion_TurnTo(MotionController *mc, float target_yaw)
{
    Motion_Stop(mc);

    mc->cmd            = MOTION_TURN_TO;
    mc->target_yaw_deg = normalize180(target_yaw);
    mc->cmd_speed      = MOTION_DEFAULT_TURN_SPEED;
    mc->start_yaw_deg  = 0.0f;
    mc->elapsed_s      = 0.0f;

    Heading_SetTarget(&mc->heading, mc->target_yaw_deg);
    Heading_SetEnabled(&mc->heading, 1);
}

void Motion_ArcCircle(MotionController *mc, float radius_cm, float speed_cm_s)
{
    Motion_Stop(mc);

    mc->cmd            = MOTION_ARC_CIRCLE;
    mc->arc_radius_mm  = radius_cm * 10.0f;
    mc->cmd_speed      = fabsf(speed_cm_s);
    mc->start_yaw_deg  = 0.0f;  /* 由 Update 设置 */
    mc->total_yaw_delta_deg = 0.0f;
    mc->elapsed_s      = 0.0f;

    /* 方向: 圆弧行驶两轮都正转, 仅差速 */
    mc->motor_dir_a = MOTOR_DIR_FWD;
    mc->motor_dir_b = MOTOR_DIR_FWD;
}

void Motion_Stop(MotionController *mc)
{
    Speed_Stop(&mc->speed);
    Heading_SetEnabled(&mc->heading, 0);
    mc->cmd   = MOTION_IDLE;
    mc->done  = 0;
    mc->motor_dir_a = MOTOR_DIR_FWD;
    mc->motor_dir_b = MOTOR_DIR_FWD;
}

/* ============================================================================
 *  核心更新
 * ============================================================================ */

uint8_t Motion_Update(MotionController *mc, float dt, float yaw,
    int32_t enc_l_delta, int32_t enc_r_delta,
    int16_t *pwm_a, int16_t *pwm_b)
{
    if (mc->cmd == MOTION_IDLE) {
        *pwm_a = 0;
        *pwm_b = 0;
        return mc->done;
    }

    mc->elapsed_s += dt;

    /* ---- 1. 里程计更新 ---- */
    _UpdateOdom(mc, enc_l_delta, enc_r_delta);

    /* ---- 2. 编码器数据送入速度环 ---- */
    Speed_UpdateEncoders(&mc->speed, enc_l_delta, enc_r_delta, 1, 1);

    /* ---- 3. 根据指令类型执行 ---- */
    switch (mc->cmd) {
    case MOTION_GO_STRAIGHT:
        goto update_straight;
    case MOTION_TURN_BY:
    case MOTION_TURN_TO:
        goto update_turn;
    case MOTION_ARC_CIRCLE:
        goto update_arc;
    default:
        break;
    }

    *pwm_a = 0;
    *pwm_b = 0;
    return mc->done;

update_straight:
{
    /* 已行驶距离 */
    float dist_traveled = mc->odom_dist_mm - mc->start_dist_mm;
    float remaining     = fabsf(mc->target_dist_mm) - dist_traveled;

    /* 到达判定 */
    if (remaining <= 0.0f) {
        mc->done = 1;
        Motion_Stop(mc);
        *pwm_a = 0; *pwm_b = 0;
        return 1;
    }

    /* 硬刹车: 最后 3cm 直接刹停, 避免低速爬行跑偏 */
    if (remaining < MOTION_HARD_BRAKE_DIST_MM) {
        mc->done = 1;
        Motion_Stop(mc);
        *pwm_a = 0; *pwm_b = 0;
        return 1;
    }

    /* 减速段: 梯形速度曲线 — 接近终点线性降速 */
    float braking_dist_mm = (mc->cmd_speed * mc->cmd_speed)
                          / (2.0f * MOTION_DECEL_CM_S2) * 10.0f;

    if (remaining < braking_dist_mm) {
        mc->braking = 1;
        float ratio = remaining / braking_dist_mm;
        mc->current_speed = mc->cmd_speed * ratio;
        if (mc->current_speed < MOTION_MIN_END_SPEED_CM_S)
            mc->current_speed = MOTION_MIN_END_SPEED_CM_S;
    } else {
        mc->current_speed = mc->cmd_speed;
    }

    /* BASE_PWM 前馈: 右轮打折补偿 */
    int16_t cur_pwm = (int16_t)(MOTION_PWM_OFFSET
        + MOTION_PWM_SLOPE * mc->current_speed);
    mc->speed.left.base_pwm  = cur_pwm;
    mc->speed.right.base_pwm = (int16_t)(cur_pwm * MOTION_PWM_RIGHT_FACTOR);

    /* 航向保持: 简单 P 修正 (Heading PID 不可用于直行, 它用于锁定角度) */
    float heading_err;
    if (mc->elapsed_s < dt * 2.0f) {
        /* 刚启动: 锁定航向 */
        Heading_Lock(&mc->heading, yaw);
        heading_err = 0.0f;
    } else {
        heading_err = normalize180(yaw - mc->heading.reference_yaw);
    }

    float correction = HEADING_HOLD_KP * heading_err;
    correction = clampf(correction, -10.0f, 10.0f);  /* 限幅 ±10cm/s */

    float left_target  = mc->current_speed - correction;
    float right_target = mc->current_speed + correction;
    if (left_target  < 2.0f) left_target  = 2.0f;
    if (right_target < 2.0f) right_target = 2.0f;

    Speed_SetDifferential(&mc->speed, left_target, right_target);

    Speed_ControlUpdate(&mc->speed, dt, pwm_a, pwm_b);
    return 0;
}

update_turn:
{
    /* 计算角度误差 */
    float error = normalize180(yaw - mc->target_yaw_deg);

    /* 完成判定: 连续 N 帧误差在容限内 */
    if (fabsf(error) < MOTION_TURN_TOLERANCE_DEG) {
        mc->turn_stable_count++;
        if (mc->turn_stable_count >= MOTION_TURN_STABLE_FRAMES) {
            /* 到位后做短刹车 — 反向短脉冲抵消惯性, 防止滑出容差 */
            mc->done = 1;
            Motion_Stop(mc);
            *pwm_a = 0; *pwm_b = 0;
            return 1;
        }
    } else {
        mc->turn_stable_count = 0;
    }

    /* P 控制: 角速度与角度误差成正比 */
    float turn_spd = clampf(fabsf(TURN_KP * error),
        TURN_MIN_SPEED, TURN_MAX_SPEED);

    /* ---- 减速区: 偏差小于 TURN_DECEL_ZONE_DEG 时比例减速 ----
     * 目的: 当接近目标角度时降低转弯速度, 防止惯性导致超调。
     * 例如 TURN_KP=1.5, error=4° → 原始速度=6cm/s → 乘以 4/10 → 2.4cm/s
     * 相比原来固定最低 2.5cm/s, 现在更平滑地过渡到低速 */
    if (fabsf(error) < TURN_DECEL_ZONE_DEG) {
        float decel_ratio = fabsf(error) / TURN_DECEL_ZONE_DEG;
        if (decel_ratio < 0.1f) decel_ratio = 0.1f;  /* 最小值保证能转 */
        turn_spd *= decel_ratio;
        if (turn_spd < TURN_MIN_SPEED) turn_spd = TURN_MIN_SPEED;
    }

    /* ---- 微分预估: 如果正快速接近目标, 进一步减速防止过冲 ----
     * error_rate < 0 表示正在接近目标 (误差在缩小)
     * 接近速率 > 30°/s 时主动减速 30%, 对抗惯性 */
    static float prev_turn_error = 0.0f;
    float error_rate = (error - prev_turn_error) / dt;
    prev_turn_error = error;
    if (error_rate < -30.0f) {
        turn_spd *= 0.7f;
    }

    /* 方向: error>0 → 需要顺时针(右转) → 左轮前、右轮后 */
    float left_target, right_target;
    if (error > 0) {
        /* 右转 (顺时针) */
        mc->motor_dir_a = MOTOR_DIR_FWD;
        mc->motor_dir_b = MOTOR_DIR_REV;
        left_target  =  turn_spd;
        right_target =  turn_spd;
    } else {
        /* 左转 (逆时针) */
        mc->motor_dir_a = MOTOR_DIR_REV;
        mc->motor_dir_b = MOTOR_DIR_FWD;
        left_target  =  turn_spd;
        right_target =  turn_spd;
    }

    /* PWM 前馈: 右轮系数补偿 (MOTION_PWM_RIGHT_FACTOR 映射自 robot_params.h) */
    int16_t cur_pwm = (int16_t)(MOTION_PWM_OFFSET
        + MOTION_PWM_SLOPE * turn_spd);
    mc->speed.left.base_pwm  = cur_pwm;
    mc->speed.right.base_pwm = (int16_t)(cur_pwm * MOTION_PWM_RIGHT_FACTOR);

    Speed_SetDifferential(&mc->speed, left_target, right_target);
    Speed_ControlUpdate(&mc->speed, dt, pwm_a, pwm_b);
    return 0;
}

update_arc:
{
    /* 首次调用: 记录起始 yaw */
    if (mc->elapsed_s < dt * 2.0f) {
        mc->start_yaw_deg = yaw;
    }

    /* 累计 yaw 变化 */
    mc->total_yaw_delta_deg = normalize180(yaw - mc->start_yaw_deg);

    /* 完成判定: 转满一圈 */
    if (fabsf(mc->total_yaw_delta_deg) >= 355.0f) {
        /* 接近一圈时允许 ±5° 容差 */
        mc->done = 1;
        Motion_Stop(mc);
        *pwm_a = 0; *pwm_b = 0;
        return 1;
    }

    /* 圆弧运动学:
     *   ω = v / R   (R 有符号: +逆时针, -顺时针)
     *   vL = v - ω×W/2 = v×(1 - W/(2R))
     *   vR = v + ω×W/2 = v×(1 + W/(2R))
     */
    float R = mc->arc_radius_mm;
    if (fabsf(R) < 10.0f) R = (R >= 0) ? 10.0f : -10.0f;  /* 防除零 */

    float ratio = MOTION_TRACK_WIDTH_MM / (2.0f * R);
    float vL = mc->cmd_speed * (1.0f - ratio);
    float vR = mc->cmd_speed * (1.0f + ratio);

    /* 限幅: 单轮速度不超过 3 倍基准速度 */
    vL = clampf(vL, -mc->cmd_speed * 3.0f, mc->cmd_speed * 3.0f);
    vR = clampf(vR, -mc->cmd_speed * 3.0f, mc->cmd_speed * 3.0f);

    /* 最小线速度 */
    if (fabsf(vL) < 2.0f) vL = (vL >= 0) ? 2.0f : -2.0f;
    if (fabsf(vR) < 2.0f) vR = (vR >= 0) ? 2.0f : -2.0f;

    int16_t cur_pwm = (int16_t)(MOTION_PWM_OFFSET
        + MOTION_PWM_SLOPE * mc->cmd_speed);
    mc->speed.left.base_pwm  = cur_pwm;
    mc->speed.right.base_pwm = (int16_t)(cur_pwm * MOTION_PWM_RIGHT_FACTOR);

    Speed_SetDifferential(&mc->speed, vL, vR);
    Speed_ControlUpdate(&mc->speed, dt, pwm_a, pwm_b);
    return 0;
}
}

/* ---- 方向获取 ---- */

int16_t Motion_GetDirA(const MotionController *mc) { return mc->motor_dir_a; }
int16_t Motion_GetDirB(const MotionController *mc) { return mc->motor_dir_b; }

/* ---- 里程计 ---- */

void Motion_ResetOdom(MotionController *mc, float yaw)
{
    mc->odom_x_mm      = 0.0f;
    mc->odom_y_mm      = 0.0f;
    mc->odom_theta_rad = 0.0f;  /* 相对于初始朝向 */
    mc->odom_dist_mm   = 0.0f;
    mc->start_yaw_deg  = yaw;
}

float Motion_GetOdomX(const MotionController *mc) { return mc->odom_x_mm; }
float Motion_GetOdomY(const MotionController *mc) { return mc->odom_y_mm; }

float Motion_GetOdomThetaDeg(const MotionController *mc)
{
    return mc->odom_theta_rad * 57.29578f;
}
