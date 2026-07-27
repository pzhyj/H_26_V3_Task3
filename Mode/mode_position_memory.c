/**
 * @file    mode_position_memory.c
 * @brief   M6: 位置记忆 — 锁定原点, 外力推走后自动回位
 *
 * 持续监控: 初始化时清零里程计, 持续检测 |位移| > 5cm。
 * 触发后执行几何导航: 转向对准原点 → 直走 → 转回原始朝向。
 *
 * 导航算法:
 *   1. 计算原点方向: θ_target = atan2(-y, -x)
 *   2. 原地转向到 θ_target
 *   3. 直线行驶 sqrt(x²+y²) 到达原点
 *   4. 转向到 0° (原始朝向)
 *   5. 归零里程计, 恢复监控
 *
 * 局限: 纯编码器里程计, 轮子打滑时误差不可纠正。
 *       仅适合短距离 (< 2m) 推走回位场景。
 */

#include "mode_common.h"
#include "../Control/motion_controller.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include <math.h>

#define POSMEM_THRESHOLD_MM     50.0f   /* 位移 > 5cm 触发回位 */
#define POSMEM_RETURN_SPEED      20.0f   /* 回位速度 (cm/s) */
#define POSMEM_TURN_TOLERANCE    3.0f    /* 转向容差 (度) */
#define POSMEM_DIST_TOLERANCE_MM 10.0f   /* 距离容差 (mm) */
#define POSMEM_TIMEOUT_S         60.0f

typedef enum {
    SUB_IDLE = 0,           /* 监控中 */
    SUB_TURN_TO_ORIGIN,     /* 转向对准原点 */
    SUB_DRIVE_TO_ORIGIN,    /* 直线驶向原点 */
    SUB_TURN_TO_ORIGINAL,   /* 转回原始朝向 */
} ReturnStep;

static MotionController g_mc;
static float     g_origin_yaw;      /* 原始朝向 (度) */
static float     g_elapsed_s;
static ReturnStep g_ret_step;
static uint8_t   g_cmd_started;
static float     g_return_dist_mm;  /* 回位距离 */
static float     g_return_angle;    /* 回位方向角 (度) */

static void init(void)
{
    Motion_Init(&g_mc);
    Motion_ResetOdom(&g_mc, g_yaw);

    g_origin_yaw    = g_yaw;
    g_elapsed_s     = 0.0f;
    g_ret_step      = SUB_IDLE;
    g_cmd_started   = 0;

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M6:POS MEM [▶]", BLACK, WHITE);
    LCD_ShowString(0, 16, "Lock pos,auto ret", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];
    int16_t pwm_a, pwm_b;
    g_elapsed_s += dt;

    /* 始终更新里程计 */
    float dx = Motion_GetOdomX(&g_mc);
    float dy = Motion_GetOdomY(&g_mc);
    float dist = sqrtf(dx * dx + dy * dy);

    /* 里程计在其他子状态仍需要更新 — 通过 Motion_Update */
    uint8_t cmd_done = 0;
    if (g_ret_step != SUB_IDLE) {
        cmd_done = Motion_Update(&g_mc, dt, g_yaw,
            g_enc_left_delta, g_enc_right_delta, &pwm_a, &pwm_b);

        if (!g_emergency_stop) {
            Motor_Set_Speed(pwm_a, pwm_b,
                Motion_GetDirA(&g_mc), Motion_GetDirB(&g_mc));
            g_pwm_left  = pwm_a;
            g_pwm_right = pwm_b;
        }
    }

    /* 状态机 */
    switch (g_ret_step) {

    case SUB_IDLE:
        Motor_Stop();
        g_pwm_left  = 0;
        g_pwm_right = 0;

        /* 编码器里程计更新 — 直接读数, 不走 Motion_Update */
        {
            float dl = (float)g_enc_left_delta * ENCODER_MM_PER_PULSE;
            float dr = (float)g_enc_right_delta * ENCODER_MM_PER_PULSE;
            float dc = (dl + dr) * 0.5f;
            float dtheta = (dr - dl) / MOTION_TRACK_WIDTH_MM;
            g_mc.odom_theta_rad += dtheta;
            g_mc.odom_x_mm     += dc * cosf(g_mc.odom_theta_rad);
            g_mc.odom_y_mm     += dc * sinf(g_mc.odom_theta_rad);
            g_mc.odom_dist_mm  += fabsf(dc);
        }

        dx = Motion_GetOdomX(&g_mc);
        dy = Motion_GetOdomY(&g_mc);
        dist = sqrtf(dx * dx + dy * dy);

        if (dist > POSMEM_THRESHOLD_MM) {
            /* 被推走 → 启动回位序列 */
            g_return_dist_mm = dist;
            /* 原点方向: atan2(-y, -x) 返回从原点指向机器人方向的反方向 */
            g_return_angle = atan2f(-dy, -dx) * 57.29578f;  /* rad→deg */
            g_ret_step     = SUB_TURN_TO_ORIGIN;
            g_cmd_started  = 0;

            /* 重新初始化 MotionController 用于回位 */
            Motion_Init(&g_mc);
            Motion_ResetOdom(&g_mc, g_yaw);
        }
        break;

    case SUB_TURN_TO_ORIGIN:
        /* 转向: 对准原点方向 (相对当前朝向) */
        if (!g_cmd_started) {
            /* 计算需要转的角度: g_return_angle 是绝对角度(相对于原始Yaw) */
            float current_theta = Motion_GetOdomThetaDeg(&g_mc);
            float delta = g_return_angle - current_theta;
            while (delta >  180.0f) delta -= 360.0f;
            while (delta < -180.0f) delta += 360.0f;

            Heading_Lock(&g_mc.heading, g_yaw);
            Motion_TurnBy(&g_mc, delta);
            g_cmd_started = 1;
        }
        if (cmd_done) {
            g_ret_step    = SUB_DRIVE_TO_ORIGIN;
            g_cmd_started = 0;
            Motion_Init(&g_mc);  /* 重置用于直行 */
            Motion_ResetOdom(&g_mc, g_yaw);
        }
        break;

    case SUB_DRIVE_TO_ORIGIN:
        /* 直行回到原点 */
        if (!g_cmd_started) {
            float dist_cm = g_return_dist_mm / 10.0f;
            Heading_Lock(&g_mc.heading, g_yaw);
            Motion_GoStraight(&g_mc, dist_cm, POSMEM_RETURN_SPEED);
            g_cmd_started = 1;
        }
        if (cmd_done) {
            g_ret_step    = SUB_TURN_TO_ORIGINAL;
            g_cmd_started = 0;
        }
        break;

    case SUB_TURN_TO_ORIGINAL:
        /* 转回原始朝向 */
        if (!g_cmd_started) {
            float delta = g_origin_yaw - g_yaw;
            while (delta >  180.0f) delta -= 360.0f;
            while (delta < -180.0f) delta += 360.0f;

            Heading_Lock(&g_mc.heading, g_yaw);
            Motion_TurnBy(&g_mc, delta);
            g_cmd_started = 1;
        }
        if (cmd_done) {
            /* 回位完成, 重置里程计, 恢复监控 */
            Motion_Init(&g_mc);
            Motion_ResetOdom(&g_mc, g_yaw);
            g_ret_step    = SUB_IDLE;
            g_cmd_started = 0;
        }
        break;
    }

    /* LCD */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        snprintf(buf, 32, "X:%+5.0f Y:%+5.0f cm",
            dx / 10.0f, dy / 10.0f);
        LCD_ShowString(0, 32, buf, BLACK, WHITE);
        snprintf(buf, 32, "Dist:%.1f cm Th:%.0f",
            dist / 10.0f, POSMEM_THRESHOLD_MM / 10.0f);
        LCD_ShowString(0, 48, buf, BLACK, WHITE);

        const char *step_names[] = {"IDLE","TURN2O","DRIVE","TURN2ORIG"};
        snprintf(buf, 32, "Step:%s          ",
            (g_ret_step <= SUB_TURN_TO_ORIGINAL)
                ? step_names[g_ret_step] : "?");
        LCD_ShowString(0, 64, buf,
            (g_ret_step != SUB_IDLE) ? RED : GREEN, WHITE);

        snprintf(buf, 32, "OriginYaw:%+5.0f    ", g_origin_yaw);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    if (g_elapsed_s > POSMEM_TIMEOUT_S) return 1;
    return 0;  /* 持续运行 */
}

static void stop(void)
{
    Motion_Stop(&g_mc);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
    LCD_ShowString(0, 112, "POS MEM STOPPED  ", BLACK, WHITE);
}

const ModeInterface mode_position_memory = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M6:POS MEM",
};
