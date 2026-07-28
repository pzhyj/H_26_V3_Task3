/**
 * @file    motion_controller.h
 * @brief   运动控制器 — 高层运动原语, 协调速度环 + 角度环 + 里程计
 *
 * 设计理念:
 *   不是传统的"位置环PID", 而是"运动原语序列器"。
 *   竞速小车实践中, "走Xcm后停下"用梯形速度曲线+速度闭环就够了,
 *   不需要外层位置PID。只有回到原点场景需要简单的几何导航。
 *
 * 运动原语:
 *   GoStraight(dist, speed) — 直线行驶指定距离 (正值前进, 负值后退)
 *   TurnBy(delta_deg)       — 相对转角 (原地 pivot)
 *   TurnTo(target_yaw)      — 绝对转角
 *   ArcCircle(radius, speed)— 圆弧行驶 (正半径=逆时针, 负半径=顺时针)
 *
 * 里程计:
 *   每周期 Δd = (ΔL+ΔR)/2, Δθ = (ΔR-ΔL)/W
 *   递推: θ += Δθ, x += Δd×cos(θ), y += Δd×sin(θ)
 */

#ifndef __MOTION_CONTROLLER_H
#define __MOTION_CONTROLLER_H

#include <stdint.h>
#include "speed_controller.h"
#include "heading_controller.h"
#include "robot_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  参数常量
 * ============================================================================ */

/** 转弯完成判定: 角度误差容限 (度) — 放宽以减少过冲判定 */
#define MOTION_TURN_TOLERANCE_DEG   3.0f

/** 转弯完成判定: 连续稳定帧数 — 减少以加快完成 */
#define MOTION_TURN_STABLE_FRAMES   8

/** 以下参数从 robot_params.h 映射, 保持 MOTION_* 命名兼容 */
#define MOTION_DECEL_CM_S2          ROBOT_DECEL_CM_S2
#define MOTION_MIN_END_SPEED_CM_S   ROBOT_MIN_END_SPEED_CM_S
#define MOTION_HARD_BRAKE_DIST_MM   ROBOT_HARD_BRAKE_DIST_MM
#define MOTION_PWM_OFFSET           ROBOT_PWM_OFFSET
#define MOTION_PWM_SLOPE            ROBOT_PWM_SLOPE
#define MOTION_PWM_RIGHT_FACTOR     ROBOT_PWM_RIGHT_FACTOR
#define MOTION_TRACK_WIDTH_MM       ROBOT_TRACK_WIDTH_MM
#define MOTION_PWM_MAX              ROBOT_PWM_MAX

/** 默认转弯速度 (cm/s) — 提升以提高流畅性 */
#define MOTION_DEFAULT_TURN_SPEED   15.0f

/* ============================================================================
 *  运动指令枚举
 * ============================================================================ */

typedef enum {
    MOTION_IDLE = 0,
    MOTION_GO_STRAIGHT,       /**< 直线行驶指定距离 */
    MOTION_TURN_BY,           /**< 相对转角 (原地 pivot) */
    MOTION_TURN_TO,           /**< 绝对转角 */
    MOTION_ARC_CIRCLE,        /**< 圆弧行驶 */
} MotionCmd;

/* ============================================================================
 *  运动控制器结构体
 * ============================================================================ */

typedef struct {
    /* ---- 当前指令 ---- */
    MotionCmd cmd;
    uint8_t  done;              /**< 1=当前指令完成 */

    /* ---- 内部控制器 ---- */
    DualSpeedController speed;  /**< 内环: 速度 PID */
    HeadingController  heading; /**< 外环: 航向 PID */

    /* ---- 里程计 (mm, rad) ---- */
    float odom_x_mm;
    float odom_y_mm;
    float odom_theta_rad;       /**< 当前朝向 (弧度, 从初始方向起算) */
    float odom_dist_mm;         /**< 累计行驶距离 (绝对值) */

    /* ---- 指令参数 ---- */
    float target_dist_mm;       /**< GO_STRAIGHT: 目标距离 (>0前进, <0后退) */
    float target_yaw_deg;       /**< TURN_TO/TURN_BY: 目标航向角 */
    float arc_radius_mm;        /**< ARC_CIRCLE: 圆弧半径 (>0逆时针, <0顺时针) */
    float cmd_speed;            /**< 当前指令的目标速度 (cm/s) */

    /* ---- 内部状态 ---- */
    float start_dist_mm;        /**< 指令开始时已行驶距离 */
    float start_yaw_deg;        /**< 指令开始时 yaw */
    float start_theta_rad;      /**< 指令开始时里程计朝向 */
    float total_yaw_delta_deg;  /**< ARC_CIRCLE: 累计 yaw 变化 */
    float elapsed_s;
    float current_speed;        /**< 当前实际目标速度 (带减速斜坡) */
    uint8_t braking;            /**< 是否已进入减速阶段 */
    uint8_t turn_stable_count;  /**< 转弯稳定帧计数 */
    int16_t motor_dir_a;        /**< 电机A方向 (MOTOR_DIR_FWD/REV) */
    int16_t motor_dir_b;        /**< 电机B方向 (MOTOR_DIR_FWD/REV) */
} MotionController;

/* ============================================================================
 *  API 函数
 * ============================================================================ */

/**
 * @brief  初始化运动控制器
 */
void Motion_Init(MotionController *mc);

/**
 * @brief  直线行驶指定距离 (非阻塞, 由 Update 驱动)
 * @param  mc          运动控制器
 * @param  dist_cm     目标距离 (cm, 正值=前进, 负值=后退)
 * @param  speed_cm_s  巡航速度 (cm/s)
 */
void Motion_GoStraight(MotionController *mc, float dist_cm, float speed_cm_s);

/**
 * @brief  相对转角 (原地 pivot, 非阻塞)
 * @param  mc        运动控制器
 * @param  delta_deg 相对角度 (度, 正值=左转, 负值=右转)
 * @note   调用前需 Heading_Lock() 锁定当前方向
 */
void Motion_TurnBy(MotionController *mc, float delta_deg);

/**
 * @brief  绝对转角 (原地 pivot, 非阻塞)
 * @param  mc         运动控制器
 * @param  target_yaw 目标航向角 (度)
 */
void Motion_TurnTo(MotionController *mc, float target_yaw);

/**
 * @brief  圆弧行驶 (非阻塞)
 * @param  mc          运动控制器
 * @param  radius_cm   圆弧半径 (cm, 正值=逆时针, 负值=顺时针)
 * @param  speed_cm_s  线速度 (cm/s)
 */
void Motion_ArcCircle(MotionController *mc, float radius_cm, float speed_cm_s);

/**
 * @brief  停止运动 (刹车, 清状态)
 */
void Motion_Stop(MotionController *mc);

/**
 * @brief  每周期更新 (10ms 调用)
 * @param  mc            运动控制器
 * @param  dt            时间间隔 (s)
 * @param  yaw           当前陀螺仪 Yaw (度)
 * @param  enc_l_delta   左轮编码器增量脉冲
 * @param  enc_r_delta   右轮编码器增量脉冲
 * @param  pwm_a         [out] 电机A PWM
 * @param  pwm_b         [out] 电机B PWM
 * @return 1=当前指令完成, 0=执行中
 */
uint8_t Motion_Update(MotionController *mc, float dt, float yaw,
    int32_t enc_l_delta, int32_t enc_r_delta,
    int16_t *pwm_a, int16_t *pwm_b);

/**
 * @brief  获取电机方向 (调用 Motor_Set_Speed 时使用)
 */
int16_t Motion_GetDirA(const MotionController *mc);
int16_t Motion_GetDirB(const MotionController *mc);

/**
 * @brief  重置里程计到原点 (x=0, y=0, θ=当前 yaw)
 * @param  mc   运动控制器
 * @param  yaw  当前陀螺仪 Yaw (度)
 */
void Motion_ResetOdom(MotionController *mc, float yaw);

/**
 * @brief  获取里程计 X 坐标 (mm)
 */
float Motion_GetOdomX(const MotionController *mc);

/**
 * @brief  获取里程计 Y 坐标 (mm)
 */
float Motion_GetOdomY(const MotionController *mc);

/**
 * @brief  获取里程计朝向 (度, 相对于初始方向)
 */
float Motion_GetOdomThetaDeg(const MotionController *mc);

#ifdef __cplusplus
}
#endif

#endif /* __MOTION_CONTROLLER_H */
