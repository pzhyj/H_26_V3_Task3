/**
 * @file    pid.c
 * @brief   增量式 PID 控制器实现
 *
 * 【增量式 PID 公式】
 *   Δu = Kp × [e(k) - e(k-1)]           ← 比例项: 误差变化率
 *      + Ki ×  e(k)                      ← 积分项: 当前误差
 *      + Kd × [e(k) - 2×e(k-1) + e(k-2)] ← 微分项: 误差加速度
 *   u(k) = u(k-1) + Δu
 *
 * 【为什么用增量式而不是位置式？】
 *   - 自然实现积分限幅（输出本身被钳位）
 *   - 切换目标时输出平滑（不用重置积分累加值）
 *   - 适合电机调速这种带输出限幅的场景
 *
 * 【积分分离策略】
 *   当 |误差| > sep_threshold 时，积分项清零（不做积分累加），
 *   让比例项主导快速逼近目标。进入阈值后才启用积分消除静差。
 *
 * 【调参经验值（MG310 + 45mm 轮子 @ 12V）】
 *   - 速度环初始值: Kp=2.0, Ki=0.5, Kd=0.1
 *   - 先解锁 Kp，加到车轮微微抖动再退回来一点
 *   - 再加 Ki 消除稳态偏差
 *   - 最后加 Kd 抑制超调（如果 Kp 调大后过冲明显）
 */

#include "pid.h"

/* ============================================================================
 *  PID_Init() — 初始化 PID 控制器
 * ============================================================================
 */
void PID_Init(PID_Controller_t *pid, float Kp, float Ki, float Kd,
              float out_min, float out_max)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;

    pid->setpoint    = 0.0f;
    pid->last_error  = 0.0f;
    pid->prev_error  = 0.0f;
    pid->integral    = 0.0f;
    pid->output      = 0.0f;

    pid->output_min   = out_min;
    pid->output_max   = out_max;
    pid->integral_max = out_max * 0.5f;  /* 积分上限 = 输出上限的 50% */

    /* 积分分离阈值: 输出范围的 30%，超过此误差暂停积分 */
    pid->sep_threshold = out_max * 0.3f;

    pid->deadband = 0.0f;
}

/* ============================================================================
 *  PID_Compute() — 单次 PID 计算
 * ============================================================================
 * 返回值是 PID 输出，已经过限幅，可直接用作 PWM 占空比。
 *
 * 调用频率: 推荐 100Hz (每 10ms)，与 Encoder_UpdateSpeed() 同步。
 * PID 系数已经适配了 dt=10ms 的时间基准（Ki/Kd 系数会随采样周期缩放）。
 * 如果改成 20ms 调用，则需要相应调整 Ki 和 Kd。
 */
float PID_Compute(PID_Controller_t *pid, float setpoint, float measured)
{
    float error;
    float p_term, i_term, d_term;
    float delta_u;

    pid->setpoint = setpoint;
    error = setpoint - measured;

    /* ---- 死区检测: 误差太小不调整，防止 PWM 在目标附近微颤 ---- */
    if (error > -pid->deadband && error < pid->deadband) {
        return pid->output;
    }

    /* ============================
     *  比例项: Kp × [e(k) - e(k-1)]
     *  反应误差变化速度，给系统快速响应
     * ============================ */
    p_term = pid->Kp * (error - pid->last_error);

    /* ============================
     *  积分项: Ki × e(k)（积分分离）
     *  当误差还大时（|error| > sep_threshold），暂停积分防止饱和
     *  进入小误差区域后启用积分消除稳态偏差
     * ============================ */
    if (error > -pid->sep_threshold && error < pid->sep_threshold) {
        /* 小误差 → 启用积分，逐步消除静差 */
        pid->integral += error;
        /* 积分限幅（抗饱和） */
        if (pid->integral > pid->integral_max) {
            pid->integral = pid->integral_max;
        } else if (pid->integral < -pid->integral_max) {
            pid->integral = -pid->integral_max;
        }
        i_term = pid->Ki * error;
    } else {
        /* 大误差 → 只靠比例项快速逼近 */
        i_term = 0.0f;
    }

    /* ============================
     *  微分项: Kd × [e(k) - 2×e(k-1) + e(k-2)]
     *  预测误差变化趋势，抑制超调和振荡
     * ============================ */
    d_term = pid->Kd * (error - 2.0f * pid->last_error + pid->prev_error);

    /* ============================
     *  增量合成 + 输出限幅
     * ============================ */
    delta_u = p_term + i_term + d_term;
    pid->output += delta_u;

    /* 输出限幅 */
    if (pid->output > pid->output_max) {
        pid->output = pid->output_max;
    } else if (pid->output < pid->output_min) {
        pid->output = pid->output_min;
    }

    /* 滑动误差历史 */
    pid->prev_error = pid->last_error;
    pid->last_error = error;

    return pid->output;
}

/* ============================================================================
 *  PID_Reset() — 重置控制器状态
 * ============================================================================
 * 在以下场景需要调用:
 *   - 从一个运动状态切换到另一个（如直线→转向）
 *   - 电机紧急停止后重新启动
 *   - 手动调整了 PID 参数
 */
void PID_Reset(PID_Controller_t *pid)
{
    pid->last_error = 0.0f;
    pid->prev_error = 0.0f;
    pid->integral   = 0.0f;
    pid->output     = 0.0f;
}

/* ============================================================================
 *  PID_SetTunings() — 在线修改 PID 系数
 * ============================================================================
 * 用于调试阶段调整参数。修改后会自动重置内部状态，
 * 避免旧误差历史与新系数不匹配导致输出跳变。
 */
void PID_SetTunings(PID_Controller_t *pid, float Kp, float Ki, float Kd)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    PID_Reset(pid);
}
