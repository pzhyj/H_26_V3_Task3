/**
 * @file    mode_straight.c
 * @brief   M1: 直线行驶 — 速度PID + 编码器航向纠正 (A方案)
 *
 * 航向纠正原理 (不依赖 MPU6050):
 *   1. 从编码器差速计算角速率: ω = (vR-vL)/轮距 [rad/s]
 *   2. P 控制器: 检测到转动 → 反向差速修正
 *   3. 无漂移: 编码器测的是实际转动, 不积分
 *
 * MPU6050 中断在 M1 期间关闭:
 *   - 消除 I2C 与编码器中断竞争 → 丢脉冲从 30% 降到可忽略
 *   - 航向纠正用编码器, 不需要陀螺仪
 *
 * 控制: Speed PID (内环) + 编码器角速率 P (外环)
 * 目标: 直线行驶指定距离
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/robot_params.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/lcd_ui.h"
#include "../BSP/mpu6050.h"
#include <math.h>

/* ============================================================================
 *  M1 直线行驶 — 模式参数 (可在线修改)
 * ============================================================================ */

/** 目标行驶距离 (cm)
 *  调大: 跑更远; 调小: 跑更近
 *  推荐范围: 10~500 */
#define STRAIGHT_TARGET_DIST_CM     200.0f

/** 目标巡航速度 (cm/s) — 匀速段的速度
 *  调大: 跑更快(可能打滑或跑偏); 调小: 更稳定(可能被 TIMEOUT 终止)
 *  注意: JGB37-520 在 12V 供电下实测最高约 80cm/s
 *  推荐范围: 20~80 */
#define STRAIGHT_TARGET_SPEED_CM_S  70.0f

/** 最大允许运行时间 (秒) — 超时强制停止
 *  根据距离÷速度估算: 200cm÷70cm/s≈3s, 留余量设15s
 *  推荐范围: 5~60 */
#define STRAIGHT_TIMEOUT_S          15.0f

/** 堵转检测超时 (ms) — 编码器无脉冲超过此时判定堵转
 *  低速时编码器脉冲稀疏(可能几个周期才有一个),超时不能太短
 *  调大: 更容忍低速/坡道; 调小: 更早发现真堵转
 *  推荐范围: 500~2000 */
#define STRAIGHT_STALL_MS           1000

/* ---- MPU6050 航向锁定参数 (主导航向纠正) ---- */

/** 航向 P 增益 — Yaw 偏差(度)→差速修正(cm/s)
 *  MPU6050 DMP 输出绝对航向角, 不会像编码器那样累积漂移,
 *  用较高的 P 值实现快速纠正
 *  调大: 纠正更快更猛(可能震荡); 调小: 纠正更柔(可能跑偏)
 *  推荐范围: 2.0~6.0 */
#define YAW_HEADING_KP              3.0f

/** 航向修正死区 (度) — Yaw 偏差小于此值不纠正
 *  调大: 减少小幅度抖动纠正; 调小: 更精确的直线
 *  推荐范围: 0.5~3.0 */
#define YAW_DEADZONE_DEG            1.0f

/** 航向修正最大输出 (cm/s) — 单轮速度差上限
 *  防止极端偏航时过度纠正导致甩尾
 *  调大: 允许更大纠正; 调小: 更保守
 *  推荐范围: 5~20 */
#define YAW_MAX_CORRECTION          10.0f

/** 航向融合权重 — MPU6050 修正量的权重 (0~1)
 *  0.7 = 70% 靠陀螺仪航向, 30% 靠编码器角速率
 *  调大: 更依赖陀螺仪(长途直线更好,但受 Yaw 漂移影响)
 *  调小: 更依赖编码器(短途更好,但受轮子打滑影响) */
#define YAW_BLEND_WEIGHT            0.7f

/* ---- 编码器航向纠正参数 (二级辅助, MPU6050 为主导) ---- */

/** 编码器角速率 P 增益 — 角速率(deg/s)→差速纠正量(cm/s)
 *  编码器测的是实际轮速差, 没有积分漂移, 用较小的 P 值即可
 *  调大: 纠正更猛(可能震荡); 调小: 纠正更柔(可能跑偏)
 *  推荐范围: 0.1~0.5 */
#define ENC_HEADING_KP              0.2f

/** 编码器航向纠正死区 — 高速段 (目标速度 ≥25cm/s)
 *  角速率小于此值不纠正, 防止小噪声引起抖动
 *  调大: 更不敏感; 调小: 更敏感
 *  推荐范围: 2~8 */
#define ENC_HEADING_DEADZONE_DEG_S  3.0f

/** 编码器航向纠正死区 — 低速段 (目标速度 <25cm/s)
 *  低速时编码器 10ms 窗口只有 1-2 个脉冲, 测速噪声大
 *  所以死区比高速段更大, 防止噪声触发错误纠正
 *  调大: 更抑制低速噪声; 调小: 低速也能纠正 */
#define ENC_HEADING_DEADZONE_LOW    8.0f

/** 编码器航向纠正最大输出 (cm/s) — 单轮速度差上限
 *  调大: 允许更大的纠正力度; 调小: 纠正更保守
 *  推荐范围: 5~20 */
#define ENC_HEADING_MAX_CORRECTION  8.0f

/* ---- 左右轮动力平衡 (右轮偏弱, 靠系数补偿而非固定偏移) ---- */

/** 左轮固定 PWM 偏置 — 正值=减左轮, 负值=减右轮
 *  设为 0, 靠 ROBOT_PWM_RIGHT_FACTOR 做比例补偿 */
#define PWM_BALANCE_L_MINUS_R       0

static DualSpeedController g_speed_ctrl;
static float    g_elapsed_s;
static int32_t  g_target_distance_mm;
static uint32_t g_last_encoder_ms;
static uint8_t  g_done_flag;
static uint8_t  g_stop_reason;
static float    g_enc_ang_vel;
static float    g_yaw_ref;     /* MPU6050 航向锁定参考值 (启动瞬间的 Yaw) */

static void init(void)
{
    char buf[32];

    /* BASE_PWM = OFFSET + SLOPE × 速度, 每个速度动态匹配
     * (使用 robot_params.h 中的统一参数) */
    int16_t dyn_pwm = (int16_t)(ROBOT_PWM_OFFSET
        + ROBOT_PWM_SLOPE * STRAIGHT_TARGET_SPEED_CM_S);
    Speed_Init(&g_speed_ctrl, dyn_pwm);
    Speed_SetTarget(&g_speed_ctrl, STRAIGHT_TARGET_SPEED_CM_S);
    Speed_ResetDistance(&g_speed_ctrl);

    g_elapsed_s          = 0.0f;
    g_target_distance_mm = (int32_t)(STRAIGHT_TARGET_DIST_CM * 10.0f);
    g_last_encoder_ms    = g_sys_time_ms;
    g_done_flag          = 0;
    g_enc_ang_vel        = 0.0f;

    /* 锁定当前航向 — 整个直行过程中以此刻的 Yaw 为参考方向
     * MPU6050 DMP 的 Yaw 是相对于上电时刻的绝对角度,
     * 这里记录的是启动瞬间的绝对航向, 后续用偏差做纠正 */
    g_yaw_ref = g_yaw;

    /* ⚠️ M1 不再关闭 MPU6050 中断!
     *   之前关闭是因为担心 Read_DMP() 的 I2C 通信阻塞编码器中断,
     *   但现在 GROUP1_IRQHandler 中编码器处理(脉冲+1+清标志)优先于 Read_DMP(),
     *   编码器中断窗口 < 0.5μs, I2C 竞争的影响可忽略。
     *   保持 MPU6050 开启以便使用航向锁定功能。 */

    UI_ClearScreen();
    UI_DrawHeader("M1 STRAIGHT", 0);
    LCD_ShowString(0, 144, "[SHORT]=START    ", UI_TEXT_DIM, UI_BG);
}

static void update(float dt)
{
    if (g_done_flag) { Motor_Stop(); return; }

    char buf[32];
    int16_t pwm_a, pwm_b;

    g_elapsed_s += dt;

    /* ---- 1. 编码器 → 速度控制器 ---- */
    int32_t left_delta  = g_enc_left_delta;
    int32_t right_delta = g_enc_right_delta;

    if (left_delta > 0 || right_delta > 0) {
        g_last_encoder_ms = g_sys_time_ms;
    }

    Speed_UpdateEncoders(&g_speed_ctrl, left_delta, right_delta, 1, 1);

    /* ---- 2. 编码器航向纠正 ----
     * 原理: ω = (vR - vL) / 轮距
     *   vR > vL → 车右偏(逆时针) → ω > 0
     *   P 纠正: 右轮减速, 左轮加速 → 抵消转动
     *
     * 低速时编码器脉冲稀疏 (~2个/周期), 测速噪声大,
     * 死区从 3→8 deg/s 防止噪声引起的错误纠正 */
    float base_speed = STRAIGHT_TARGET_SPEED_CM_S;
    float vL = (float)Speed_GetLeftSpeed_x10(&g_speed_ctrl) / 10.0f;
    float vR = (float)Speed_GetRightSpeed_x10(&g_speed_ctrl) / 10.0f;
    float v_diff_mm_s = (vR - vL) * 10.0f;
    /* 角速率 = 速度差 / 轮距, 乘以 180/π ≈ 57.3 转为 deg/s */
    float ang_vel_deg_s = v_diff_mm_s / ROBOT_TRACK_WIDTH_MM * 57.29578f;

    /* 动态死区: 低速段放宽, 避免噪声触发错误纠正 */
    float deadzone = (base_speed < 25.0f)
        ? ENC_HEADING_DEADZONE_LOW : ENC_HEADING_DEADZONE_DEG_S;

    float correction;
    if (fabsf(ang_vel_deg_s) < deadzone) {
        correction = 0.0f;
    } else {
        correction = ENC_HEADING_KP * ang_vel_deg_s;
    }
    if (correction >  ENC_HEADING_MAX_CORRECTION) correction =  ENC_HEADING_MAX_CORRECTION;
    if (correction < -ENC_HEADING_MAX_CORRECTION) correction = -ENC_HEADING_MAX_CORRECTION;

    g_enc_ang_vel = ang_vel_deg_s;

    /* ---- 3. MPU6050 航向修正 (主导) ----
     * 原理: 计算当前 Yaw 与锁定参考的偏差, P 控制器输出差速修正量。
     * 陀螺仪输出绝对航向角, 不会像编码器积分那样漂移,
     * 适合做长距离直线的"宏观"方向保持。
     *
     * 偏差归一化: 处理 ±180° 环绕 (例如 +179°→-179° 的跳变) */
    float yaw_error = g_yaw - g_yaw_ref;
    while (yaw_error >  180.0f) yaw_error -= 360.0f;
    while (yaw_error < -180.0f) yaw_error += 360.0f;

    float yaw_correction;
    if (fabsf(yaw_error) < YAW_DEADZONE_DEG) {
        yaw_correction = 0.0f;  /* 死区内不纠正, 避免小抖动 */
    } else {
        yaw_correction = YAW_HEADING_KP * yaw_error;
    }
    /* 限幅: 防止极端偏航时过度纠正 */
    if (yaw_correction >  YAW_MAX_CORRECTION) yaw_correction =  YAW_MAX_CORRECTION;
    if (yaw_correction < -YAW_MAX_CORRECTION) yaw_correction = -YAW_MAX_CORRECTION;

    /* ---- 融合: MPU6050 航向(宏观) + 编码器角速率(微观) ----
     * YAW_BLEND_WEIGHT 控制 MPU6050 的权重:
     *   = 0.7: 70% MPU + 30% 编码器 → 长途直线好, 短时打滑有编码器兜底
     *   = 1.0: 纯 MPU6050 → 依赖陀螺仪精度
     *   = 0.0: 纯编码器 → 无漂移但响应慢 */
    float blended_correction = YAW_BLEND_WEIGHT * yaw_correction
                             + (1.0f - YAW_BLEND_WEIGHT) * correction;
    correction = blended_correction;

    /* ---- 终点减速: 接近目标时线性降速 ----
     * 刹车距 d = v²/(2a). 剩余 < d 时速度 = 目标 × (剩余/d)
     * 这是梯形速度曲线的"减速段"实现 */
    int32_t dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);
    int32_t remaining_mm = g_target_distance_mm - dist_mm;
    float braking_dist_cm = (base_speed * base_speed)
                          / (2.0f * ROBOT_DECEL_CM_S2);
    float braking_dist_mm = braking_dist_cm * 10.0f;

    /* 硬刹车: 剩余距离不足 ROBOT_HARD_BRAKE_DIST_MM → 直接刹停
     * 避免低速爬行阶段编码器噪声导致跑偏, 提高停止精度 */
    if (remaining_mm > 0 && remaining_mm < ROBOT_HARD_BRAKE_DIST_MM) {
        Motor_Stop();
        g_done_flag = 1;
        g_stop_reason = 0;  /* 正常完成 (不再触发 STALL) */
        return;
    }

    if (remaining_mm > 0 && (float)remaining_mm < braking_dist_mm) {
        /* 线性降速: 速度与剩余距离成正比
         * 越接近终点速度越低, 保证平缓停车 */
        float ratio = (float)remaining_mm / braking_dist_mm;
        base_speed = base_speed * ratio;
        if (base_speed < ROBOT_MIN_END_SPEED_CM_S)
            base_speed = ROBOT_MIN_END_SPEED_CM_S;
    }

    /* BASE_PWM: 右轮系数补偿 (右轮弱→ROBOT_PWM_RIGHT_FACTOR增强)
     * 使用 robot_params.h 中的统一参数 */
    int16_t cur_pwm = (int16_t)(ROBOT_PWM_OFFSET + ROBOT_PWM_SLOPE * base_speed);
    g_speed_ctrl.left.base_pwm  = cur_pwm - PWM_BALANCE_L_MINUS_R;
    g_speed_ctrl.right.base_pwm = (int16_t)(cur_pwm * ROBOT_PWM_RIGHT_FACTOR);

    float left_target  = base_speed + correction;
    float right_target = base_speed - correction;
    /* 最小速度保护: 低于 5cm/s 编码器可能测不准, 保持最低速
     * 最大速度: 不超过目标速度 (STRAIGHT_TARGET_SPEED_CM_S) */
    if (left_target  < 5.0f)  left_target  = 5.0f;
    if (right_target < 5.0f)  right_target = 5.0f;
    if (left_target  > STRAIGHT_TARGET_SPEED_CM_S) left_target  = STRAIGHT_TARGET_SPEED_CM_S;
    if (right_target > STRAIGHT_TARGET_SPEED_CM_S) right_target = STRAIGHT_TARGET_SPEED_CM_S;

    Speed_SetDifferential(&g_speed_ctrl, left_target, right_target);

    /* ---- 3. 速度 PID ---- */
    Speed_ControlUpdate(&g_speed_ctrl, dt, &pwm_a, &pwm_b);

    /* ---- 4. 驱动电机 ---- */
    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* ---- 5. LCD 刷新 (每 200ms) — 全面数据显示 ----
     * 布局 (Y 坐标):
     *   Y=20 Tgt:200cm 70cm/s   目标距离+速度
     *   Y=26 ████████░░         进度条 (4px)
     *   Y=34 Dist 174/200 Rm:26 已走/剩余
     *   Y=46 Spd L:68.2 R:67.8  实时左右速度
     *   Y=58 PWM L:680  R:687   左右PWM
     *   Y=70 Yaw +0.3 Ref +0.0  当前Yaw/锁定参考
     *   Y=82 YawE +0.3 Cor +0.8 航向偏差/修正量
     *   Y=94 AngVel +0.5 deg/s  编码器角速率
     *   Y=106 L/R 1.01 Brk:OFF  行程比/刹车状态
     *   Y=118 Time   3.2s        已用时间
     *   底部: 状态栏 [●]STOP */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;

        /* 目标行 */
        snprintf(buf, 32, "Tgt:%3dcm %2.0fcm/s     ",
            (int)STRAIGHT_TARGET_DIST_CM, STRAIGHT_TARGET_SPEED_CM_S);
        LCD_ShowString(0, 20, buf, UI_TEXT, UI_BG);

        /* 进度条 */
        float progress = (float)dist_mm / (float)g_target_distance_mm;
        if (progress > 1.0f) progress = 1.0f;
        UI_DrawProgressBar(26, progress, UI_ACCENT);

        /* 距离信息 */
        snprintf(buf, 32, "Dist%4d/%4d Rm:%3dcm",
            (int)(dist_mm / 10), (int)STRAIGHT_TARGET_DIST_CM,
            (int)(remaining_mm / 10));
        LCD_ShowString(0, 34, buf, UI_TEXT, UI_BG);

        /* 实时速度 */
        snprintf(buf, 32, "Spd L:%5.1f R:%5.1f cm/s", vL, vR);
        LCD_ShowString(0, 46, buf, UI_TEXT, UI_BG);

        /* PWM 输出 */
        snprintf(buf, 32, "PWM L:%4d  R:%4d     ", (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 58, buf, UI_TEXT_DIM, UI_BG);

        /* 航向信息 */
        float yaw_err = g_yaw - g_yaw_ref;
        while (yaw_err >  180.0f) yaw_err -= 360.0f;
        while (yaw_err < -180.0f) yaw_err += 360.0f;
        snprintf(buf, 32, "Yaw%+5.1f Ref%+5.1f    ", g_yaw, g_yaw_ref);
        LCD_ShowString(0, 70, buf, UI_BLUE, UI_BG);

        /* 航向偏差 + 纠正量 */
        snprintf(buf, 32, "YawE%+5.1f Cor%+5.1f c/s",
            yaw_err, correction);
        LCD_ShowString(0, 82, buf, UI_TEXT, UI_BG);

        /* 编码器角速率 */
        snprintf(buf, 32, "AngVel %+5.1f deg/s    ", g_enc_ang_vel);
        LCD_ShowString(0, 94, buf, UI_TEXT_DIM, UI_BG);

        /* 左右轮行程比 (诊断动力平衡) */
        int32_t dist_l = Speed_GetLeftDistance(&g_speed_ctrl);
        int32_t dist_r = Speed_GetRightDistance(&g_speed_ctrl);
        float lr = (dist_r > 10) ? (float)dist_l / (float)dist_r : 1.0f;
        snprintf(buf, 32, "L/R %5.3f Brk:%s      ",
            lr, (remaining_mm < ROBOT_HARD_BRAKE_DIST_MM) ? "ON " : "OFF");
        LCD_ShowString(0, 106, buf, UI_TEXT_DIM, UI_BG);

        /* 已用时间 */
        snprintf(buf, 32, "Time %5.1f s          ", g_elapsed_s);
        LCD_ShowString(0, 118, buf, UI_TEXT_DIM, UI_BG);

        /* 状态栏 */
        UI_DrawStatusBar("[●]STOP");
    }
}

static uint8_t is_done(void)
{
    /* ⚠️ 关键: 如果 update() 中已通过硬刹车设置了 g_done_flag,
     *   说明已正常到达终点, 直接返回 1, 不要再走 STALL/TIMEOUT 判断。
     *   否则硬刹车后编码器停止 → 500ms 后 STALL 误触发 (g_stop_reason=2) */
    if (g_done_flag) return 1;

    int32_t dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);

    if (dist_mm >= g_target_distance_mm)   { g_stop_reason = 0; return 1; }
    if (g_elapsed_s > STRAIGHT_TIMEOUT_S)  { g_stop_reason = 1; return 1; }
    if (g_sys_time_ms - g_last_encoder_ms > STRAIGHT_STALL_MS)
                                           { g_stop_reason = 2; return 1; }
    return 0;
}

static void stop(void)
{
    char buf[32];
    int32_t dist_mm;

    g_done_flag = 1;
    Speed_Stop(&g_speed_ctrl);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;

    /* MPU6050 中断不再需要恢复 — init() 中从未关闭 */

    dist_mm = Speed_GetAverageDistance(&g_speed_ctrl);
    snprintf(buf, 32, "Dist: %3d/%3d cm  ",
        (int)(dist_mm / 10), (int)STRAIGHT_TARGET_DIST_CM);
    LCD_ShowString(0, 32, buf, BLACK, WHITE);

    switch (g_stop_reason) {
        case 0: snprintf(buf, 32, "STOP: DIST OK      "); break;
        case 1: snprintf(buf, 32, "STOP: TIMEOUT!     "); break;
        case 2: snprintf(buf, 32, "STOP: STALL!       "); break;
        default:snprintf(buf, 32, "STOP: ???          "); break;
    }
    LCD_ShowString(0, 144, buf,
        (g_stop_reason == 0) ? GREEN : RED, WHITE);

    /* 左右轮行程对比 — 诊断哪边动力强 */
    int32_t dist_l = Speed_GetLeftDistance(&g_speed_ctrl);
    int32_t dist_r = Speed_GetRightDistance(&g_speed_ctrl);
    snprintf(buf, 32, "L:%3dcm R:%3dcm       ",
        (int)(dist_l / 10), (int)(dist_r / 10));
    LCD_ShowString(0, 64, buf, BLACK, WHITE);
    if (dist_r > 0) {
        snprintf(buf, 32, "L/R=%.2f            ",
            (float)dist_l / (float)dist_r);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);
    }
}

const ModeInterface mode_straight = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M1:STRAIGHT",
};
