/**
 * @file    mode_position_memory.c
 * @brief   M6: 位置记忆 — 锁原点后推走自动回位 (MPU6050 航向 + 编码器测距)
 *
 * 【功能说明】
 *   进入模式后记录当前位置为原点 (x=0, y=0, yaw_ref)。
 *   当外力将小车推离原点超过 5cm, 小车自动执行回位序列:
 *     1. 原地转向对准原点方向 (atan2 计算目标航向)
 *     2. MPU6050 航向锁定直行到达原点
 *     3. 原地转回原始朝向
 *   回位完成后重置里程计, 继续监控等待下一次推离。
 *   无超时限制, 持续运行直到按键退出。
 *
 * 【导航原理】
 *   编码器里程计: 每 10ms 累加位移 (dx, dy) 和角度变化 (dθ):
 *     Δd = (ΔL + ΔR) / 2        — 本周期行驶距离
 *     Δθ = (ΔR - ΔL) / 轮距     — 本周期角度变化 (rad)
 *     x += Δd × cos(θ), y += Δd × sin(θ)
 *
 *   当被推离原点时, 用 atan2(-y, -x) 计算指向原点的方向角,
 *   用 MPU6050 的 g_yaw 做绝对航向控制。
 *
 * 【相比旧版的改进】
 *   - 不依赖 MotionController (避免状态重初始化问题)
 *   - 航向控制直接用 MPU6050 g_yaw (绝对值, 无漂移累积)
 *   - 回位距离用编码器脉冲测量 (短距离精度足够)
 *   - 无限监控, 不设超时
 *
 * 【局限】
 *   - 纯编码器里程计在轮子打滑时误差不可纠正
 *   - 只适合短距离 (<2m) 推走回位场景
 *   - 被动推动时编码器可能漏脉冲 (轮子转速低)
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/robot_params.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include <math.h>

/* ============================================================================
 *  可调参数
 * ============================================================================ */

/** 触发回位的位移阈值 (mm) — 小车被推离原点超过此距离自动触发回位
 *  调大: 更不敏感(容忍更多偏离); 调小: 更敏感(更快触发)
 *  推荐范围: 30~80 */
#define POSMEM_THRESHOLD_MM     50.0f

/** 回位直行速度 (cm/s) — 驶回原点时的巡航速度
 *  调大: 更快回位(可能超程); 调小: 更精确
 *  推荐范围: 15~35 */
#define POSMEM_RETURN_SPEED      25.0f

/** 转向容差 (度) — 角度偏差小于此值认为已对准
 *  推荐范围: 1.5~4.0 */
#define POSMEM_TURN_TOLERANCE    2.0f

/** 转向 P 增益 — 角度偏差→转弯速度
 *  调大: 大偏差时转向更快; 调小: 防震荡
 *  推荐范围: 1.0~3.0 */
#define POSMEM_TURN_KP           1.5f

/** 转向最小速度 (cm/s) — 确保能克服静摩擦启动
 *  推荐范围: 1.5~3.0 */
#define POSMEM_TURN_MIN_SPD      2.0f

/** 转向最大速度 (cm/s) — 防止高速旋转
 *  推荐范围: 10~18 */
#define POSMEM_TURN_MAX_SPD      14.0f

/** 航向锁定 P 增益 — 直行回位时的航向保持力度
 *  推荐范围: 2.0~5.0 */
#define POSMEM_HDG_KP            3.0f

/** 航向锁定最大修正 (cm/s) — 直行时的单轮速度差上限
 *  推荐范围: 5~15 */
#define POSMEM_HDG_MAX_CORR      10.0f

/** 距离到达容差 (mm) — 行驶距离偏差小于此值认为已到达
 *  推荐范围: 5~20 */
#define POSMEM_DIST_TOLERANCE_MM 10.0f

/* ============================================================================
 *  回位子状态枚举
 * ============================================================================ */

typedef enum {
    SUB_MONITOR = 0,        /**< 监控中 — 等待被推离 */
    SUB_TURN_TO_ORIGIN,     /**< 转向对准原点方向 */
    SUB_DRIVE_HOME,         /**< 航向锁定直行驶回原点 */
    SUB_TURN_TO_ORIGINAL,   /**< 转回原始朝向 */
} ReturnStep;

/* ============================================================================
 *  静态变量
 * ============================================================================ */

static DualSpeedController g_sc;       /**< 速度控制器 (直行用) */
static float    g_origin_yaw;          /**< 锁定时的绝对 Yaw (度) */
static float    g_odom_x_mm;           /**< 里程计 X 坐标 (mm, 右为正) */
static float    g_odom_y_mm;           /**< 里程计 Y 坐标 (mm, 前为正) */
static float    g_odom_theta_rad;      /**< 里程计累积朝向 (rad) */
static float    g_elapsed_s;           /**< 已运行时间 */
static ReturnStep g_ret_step;          /**< 当前回位子状态 */
static float    g_return_dist_mm;      /**< 回位需要行驶的距离 */
static float    g_target_yaw;          /**< 回位目标航向 (度) */
static float    g_dist_traveled_mm;    /**< 直行阶段已行驶距离 */

/* ============================================================================
 *  内部辅助函数
 * ============================================================================ */

/**
 * @brief  归一化角度到 [-180, 180]
 */
static float _Norm180(float a)
{
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/* ============================================================================
 *  模式接口实现
 * ============================================================================ */

static void init(void)
{
    /* 初始化速度控制器 — 不需要 MotionController */
    int16_t base_pwm = (int16_t)(ROBOT_PWM_OFFSET
        + ROBOT_PWM_SLOPE * POSMEM_RETURN_SPEED);
    Speed_Init(&g_sc, base_pwm);

    /* 锁原点: (x=0, y=0, yaw=当前绝对Yaw)
     * MPU6050 的 Yaw 是相对上电时刻的, 这里记录绝对值即可 */
    g_origin_yaw      = g_yaw;
    g_odom_x_mm       = 0.0f;
    g_odom_y_mm       = 0.0f;
    g_odom_theta_rad  = 0.0f;
    g_elapsed_s       = 0.0f;
    g_ret_step        = SUB_MONITOR;
    g_return_dist_mm  = 0.0f;
    g_target_yaw      = 0.0f;
    g_dist_traveled_mm = 0.0f;

    Motor_Stop();

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M6:POS MEM  [■]", BLACK, WHITE);
    LCD_ShowString(0, 16, "Origin locked   ", BLACK, WHITE);
    LCD_ShowString(0, 32, "Push me to test ", GRAY, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=START    ", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    g_elapsed_s += dt;

    /* ---- 编码器里程计更新 (所有子状态都执行) ----
     * 通过累加每 10ms 的编码器增量来追踪小车相对原点的位移。
     * 这是差速底盘里程计的简化实现:
     *   - 直线段位移 dc = 两轮平均增量
     *   - 角度变化 dθ = 两轮差 / 轮距
     *   - 用当前朝向 θ 分解 dx, dy */
    float dl = (float)g_enc_left_delta * ROBOT_MM_PER_PULSE;
    float dr = (float)g_enc_right_delta * ROBOT_MM_PER_PULSE;
    float dc = (dl + dr) * 0.5f;
    float dtheta = (dr - dl) / ROBOT_TRACK_WIDTH_MM;  /* rad */

    g_odom_theta_rad += dtheta;
    g_odom_x_mm += dc * cosf(g_odom_theta_rad);
    g_odom_y_mm += dc * sinf(g_odom_theta_rad);

    /* 当前离原点的距离 */
    float dist_from_origin = sqrtf(g_odom_x_mm * g_odom_x_mm
                                 + g_odom_y_mm * g_odom_y_mm);

    /* ================================================================
     *  状态机
     * ================================================================ */

    switch (g_ret_step) {

    /* ---- MONITOR: 等待被推离 ---- */
    case SUB_MONITOR:
        Motor_Stop();
        g_pwm_left  = 0;
        g_pwm_right = 0;

        if (dist_from_origin > POSMEM_THRESHOLD_MM) {
            /* 被推离超过阈值 → 计算回位参数并启动
             * atan2(-y, -x): 从当前位置指向原点的方向角 (弧度)
             * 乘以 57.3 转为度, 加上原点时刻的绝对 yaw 得到目标绝对航向 */
            g_return_dist_mm = dist_from_origin;
            g_target_yaw = g_origin_yaw
                + atan2f(-g_odom_y_mm, -g_odom_x_mm) * 57.29578f;
            g_target_yaw = _Norm180(g_target_yaw);

            g_ret_step = SUB_TURN_TO_ORIGIN;
        }
        break;

    /* ---- TURN_TO_ORIGIN: 原地转向对准原点方向 ---- */
    case SUB_TURN_TO_ORIGIN: {
        /* 计算角度偏差 */
        float yaw_err = _Norm180(g_yaw - g_target_yaw);

        if (fabsf(yaw_err) < POSMEM_TURN_TOLERANCE) {
            /* 已对准 → 刹车 → 进入直行阶段
             * 重置速度控制器和距离计数, 准备直行回原点 */
            Motor_Stop();
            Speed_ResetDistance(&g_sc);
            Speed_Init(&g_sc, (int16_t)(ROBOT_PWM_OFFSET
                + ROBOT_PWM_SLOPE * POSMEM_RETURN_SPEED));
            g_dist_traveled_mm = 0.0f;
            g_ret_step = SUB_DRIVE_HOME;
            break;
        }

        /* P 控制原地转向: 速度与角度偏差成正比
         * 右转(yaw_err>0): 左轮 FWD, 右轮 REV
         * 左转(yaw_err<0): 左轮 REV, 右轮 FWD */
        float turn_spd = fabsf(POSMEM_TURN_KP * yaw_err);
        if (turn_spd < POSMEM_TURN_MIN_SPD) turn_spd = POSMEM_TURN_MIN_SPD;
        if (turn_spd > POSMEM_TURN_MAX_SPD) turn_spd = POSMEM_TURN_MAX_SPD;

        int16_t cur_pwm = (int16_t)(ROBOT_PWM_OFFSET
            + ROBOT_PWM_SLOPE * turn_spd);

        if (yaw_err > 0) {
            Motor_Set_Speed(cur_pwm, cur_pwm, MOTOR_DIR_FWD, MOTOR_DIR_REV);
        } else {
            Motor_Set_Speed(cur_pwm, cur_pwm, MOTOR_DIR_REV, MOTOR_DIR_FWD);
        }
        g_pwm_left  = cur_pwm;
        g_pwm_right = cur_pwm;
        break;
    }

    /* ---- DRIVE_HOME: MPU6050 航向锁定直行驶回原点 ---- */
    case SUB_DRIVE_HOME: {
        /* 编码器增量 → 更新已行驶距离 */
        g_dist_traveled_mm += dc;

        /* 到达判定: 行驶距离 >= 目标距离 - 容差 */
        if (g_dist_traveled_mm >= g_return_dist_mm - POSMEM_DIST_TOLERANCE_MM) {
            Motor_Stop();
            g_ret_step = SUB_TURN_TO_ORIGINAL;
            break;
        }

        /* MPU6050 航向锁定: 计算与目标航向的偏差 → P 控制差速修正
         * 目标航向是早就算好的 g_target_yaw, 直行中要一直对着这个方向 */
        float yaw_err = _Norm180(g_yaw - g_target_yaw);
        float hdg_corr = POSMEM_HDG_KP * yaw_err;
        if (hdg_corr >  POSMEM_HDG_MAX_CORR) hdg_corr =  POSMEM_HDG_MAX_CORR;
        if (hdg_corr < -POSMEM_HDG_MAX_CORR) hdg_corr = -POSMEM_HDG_MAX_CORR;

        float left_target  = POSMEM_RETURN_SPEED - hdg_corr;
        float right_target = POSMEM_RETURN_SPEED + hdg_corr;
        if (left_target  < 3.0f) left_target  = 3.0f;
        if (right_target < 3.0f) right_target = 3.0f;

        /* 动态 BASE_PWM */
        int16_t cur_pwm = (int16_t)(ROBOT_PWM_OFFSET
            + ROBOT_PWM_SLOPE * POSMEM_RETURN_SPEED);
        g_sc.left.base_pwm  = cur_pwm;
        g_sc.right.base_pwm = (int16_t)(cur_pwm * ROBOT_PWM_RIGHT_FACTOR);

        Speed_SetDifferential(&g_sc, left_target, right_target);

        Speed_UpdateEncoders(&g_sc, g_enc_left_delta, g_enc_right_delta, 1, 1);

        int16_t pwm_a, pwm_b;
        Speed_ControlUpdate(&g_sc, dt, &pwm_a, &pwm_b);

        if (!g_emergency_stop) {
            Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
            g_pwm_left  = pwm_a;
            g_pwm_right = pwm_b;
        }
        break;
    }

    /* ---- TURN_TO_ORIGINAL: 原地转回原始朝向 ---- */
    case SUB_TURN_TO_ORIGINAL: {
        float yaw_err = _Norm180(g_yaw - g_origin_yaw);

        if (fabsf(yaw_err) < POSMEM_TURN_TOLERANCE) {
            /* 已回到原始朝向 → 重置里程计 → 恢复监控
             * 准备接收下一次推离事件 */
            Motor_Stop();
            g_odom_x_mm      = 0.0f;
            g_odom_y_mm      = 0.0f;
            g_odom_theta_rad = 0.0f;
            g_ret_step       = SUB_MONITOR;
            break;
        }

        /* 原地转向回原始朝向 (逻辑同 SUB_TURN_TO_ORIGIN) */
        float turn_spd = fabsf(POSMEM_TURN_KP * yaw_err);
        if (turn_spd < POSMEM_TURN_MIN_SPD) turn_spd = POSMEM_TURN_MIN_SPD;
        if (turn_spd > POSMEM_TURN_MAX_SPD) turn_spd = POSMEM_TURN_MAX_SPD;

        int16_t cur_pwm = (int16_t)(ROBOT_PWM_OFFSET
            + ROBOT_PWM_SLOPE * turn_spd);

        if (yaw_err > 0) {
            Motor_Set_Speed(cur_pwm, cur_pwm, MOTOR_DIR_FWD, MOTOR_DIR_REV);
        } else {
            Motor_Set_Speed(cur_pwm, cur_pwm, MOTOR_DIR_REV, MOTOR_DIR_FWD);
        }
        g_pwm_left  = cur_pwm;
        g_pwm_right = cur_pwm;
        break;
    }
    } /* end switch */

    /* ---- LCD 刷新 (每 200ms) ---- */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;

        /* 位置显示 */
        snprintf(buf, 32, "X:%+5.1f Y:%+5.1f cm",
            g_odom_x_mm / 10.0f, g_odom_y_mm / 10.0f);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);

        snprintf(buf, 32, "Dist:%.1f Th:%.0f cm",
            dist_from_origin / 10.0f, POSMEM_THRESHOLD_MM / 10.0f);
        LCD_ShowString(0, 64, buf, BLACK, WHITE);

        /* 子状态显示 */
        const char *step_names[] = {"MONITOR","TURN->O","DRIVE","TURN->ORG"};
        uint16_t step_color = (g_ret_step == SUB_MONITOR) ? GREEN : RED;
        snprintf(buf, 32, "Step:%-10s",
            (g_ret_step <= SUB_TURN_TO_ORIGINAL) ? step_names[g_ret_step] : "?");
        LCD_ShowString(0, 80, buf, step_color, WHITE);

        /* 航向信息 */
        snprintf(buf, 32, "Yaw:%+6.1f Org:%+6.1f", g_yaw, g_origin_yaw);
        LCD_ShowString(0, 96, buf, BLACK, WHITE);

        if (g_ret_step != SUB_MONITOR) {
            snprintf(buf, 32, "TgtYaw:%+5.0f       ", g_target_yaw);
            LCD_ShowString(0, 112, buf, BLUE, WHITE);
        }

        snprintf(buf, 32, "Time: %.0f s        ", g_elapsed_s);
        LCD_ShowString(0, 144, buf, GRAY, WHITE);
    }
}

/**
 * @brief  判断模式是否完成 — M6 无超时, 永远不自动完成
 * @return 始终返回 0 (持续监控, 直到按键退出)
 */
static uint8_t is_done(void)
{
    return 0;  /* 无限监控, 不自动退出 */
}

static void stop(void)
{
    Speed_Stop(&g_sc);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
    LCD_ShowString(0, 128, "POS MEM STOP     ", BLACK, WHITE);
}

const ModeInterface mode_position_memory = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M6:POS MEM",
};
