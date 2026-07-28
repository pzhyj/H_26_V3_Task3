/**
 * @file    mode_manager.c
 * @brief   模式管理器实现
 */

#include "mode_manager.h"
#include "key.h"
#include "../BSP/motor.h"

/* ---- 模式接口前向声明 ---- */
extern const ModeInterface mode_idle;
extern const ModeInterface mode_straight;
extern const ModeInterface mode_line_track;
extern const ModeInterface mode_turn_test;
extern const ModeInterface mode_square;
extern const ModeInterface mode_angle_memory;
extern const ModeInterface mode_position_memory;
extern const ModeInterface mode_circle;
extern const ModeInterface mode_back_forth;
extern const ModeInterface mode_pwm_calibrate;
extern const ModeInterface mode_speed_plot;

static const ModeInterface *g_modes[MODE_COUNT] = {
    &mode_idle,              /* M0: 待机调试 */
    &mode_straight,          /* M1: 直线行驶 */
    &mode_line_track,        /* M2: 灰度巡线 */
    &mode_turn_test,         /* M3: 原地转弯测试 */
    &mode_square,            /* M4: 正方形轨迹 3 圈 */
    &mode_angle_memory,      /* M5: 角度记忆 + 自动回正 */
    &mode_position_memory,   /* M6: 位置记忆 + 自动回原点 */
    &mode_circle,            /* M7: 圆弧行驶 3 圈 + LED */
    &mode_back_forth,        /* M8: 前进后退 100cm × 3 */
    &mode_pwm_calibrate,     /* M9: PWM 线性模型标定 */
    &mode_speed_plot,        /* M10: 速度曲线+UART调参 */
};

static uint8_t g_running = 0;  /* 当前模式是否在运行 */

/* ============================================================================
 *  API 实现
 * ============================================================================ */

void ModeMgr_Init(void)
{
    g_current_mode  = MODE_IDLE;
    g_running       = 0;
    g_emergency_stop = 0;

    /* 初始化 M0 待机模式 */
    g_modes[MODE_IDLE]->init();
}

/**
 * @brief  处理按键事件 — 模式切换和启停控制
 *
 * 按键行为定义:
 *   短按 (<500ms):
 *     - 模式未运行时: 启动当前模式 (先 init 再运行)
 *     - 模式运行中:   停止当前模式并重新 init (刷新显示, 等待再次启动)
 *   长按 (500ms~5s):
 *     - 停止当前模式 → 切换到下一个 → init 显示信息 (但不自动启动!)
 *     - 用户需再短按一次才会启动新选中的模式
 *   双击 (<500ms×2, 间隔<400ms):
 *     - 紧急停车 (停止 + 切回 M0 + 置急停标志)
 *   超长按 (>5s):
 *     - 强制回到 M0 待机 (清除急停)
 */
void ModeMgr_HandleKey(KeyEvent event)
{
    switch (event) {
    case KEY_EVENT_SHORT:
        /* 短按: 启动/停止
         * 运行中 → 停止并刷新显示; 停止中 → 启动 */
        if (g_running) {
            /* 停止当前模式, 重新 init 以刷新 LCD 显示
             * (此时模式只是显示了信息, 并未在运行) */
            g_modes[g_current_mode]->stop();
            g_modes[g_current_mode]->init();
            g_running = 0;
        } else {
            /* 启动: 清除急停标志 → 重新 init (确保参数复位) → 开始运行 */
            g_emergency_stop = 0;
            g_modes[g_current_mode]->init();
            g_running = 1;
        }
        break;

    case KEY_EVENT_LONG:
        /* 长按: 切换到下一个模式 (仅显示信息, 不自动启动)
         * 这样用户可以先查看模式信息, 确认后再短按启动。
         *
         * ⚠️ 变更前: 长按后自动 init 并可直接运行
         *   变更后: 长按后 init 显示但不运行, 需短按才能启动 */
        if (g_running) {
            g_modes[g_current_mode]->stop();
            Motor_Stop();
            g_running = 0;
        }
        /* 循环切换到下一个模式 */
        g_current_mode = (g_current_mode + 1) % MODE_COUNT;
        /* init 显示模式信息, 但 g_running=0 不启动 */
        g_modes[g_current_mode]->init();
        break;

    case KEY_EVENT_DOUBLE:
        /* 双击: 紧急停车 — 无论当前状态, 立即刹车 + 切回 M0 */
        g_emergency_stop = 1;
        g_running = 0;
        g_modes[g_current_mode]->stop();
        Motor_Stop();
        g_current_mode = MODE_IDLE;
        g_modes[MODE_IDLE]->init();
        break;

    case KEY_EVENT_VERYLONG:
        /* 超长按: 强制回到 M0 待机 (清除急停标志, 恢复正常状态) */
        if (g_running) {
            g_modes[g_current_mode]->stop();
            Motor_Stop();
        }
        g_current_mode = MODE_IDLE;
        g_running = 0;
        g_emergency_stop = 0;
        g_modes[MODE_IDLE]->init();
        break;

    default:
        break;
    }
}

const char *ModeMgr_GetName(void)
{
    return g_modes[g_current_mode]->name;
}

uint8_t ModeMgr_IsRunning(void)
{
    return g_running;
}

void ModeMgr_SetRunning(uint8_t running)
{
    g_running = running;
}

/* ============================================================================
 *  模式接口获取
 * ============================================================================ */

const ModeInterface *Mode_GetInterface(ModeID mode)
{
    if (mode >= MODE_COUNT) return NULL;
    return g_modes[mode];
}
