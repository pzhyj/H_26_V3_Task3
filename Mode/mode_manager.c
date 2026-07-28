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
 * @brief  处理按键事件
 */
void ModeMgr_HandleKey(KeyEvent event)
{
    switch (event) {
    case KEY_EVENT_SHORT:
        /* 短按: 启动/停止 */
        if (g_running) {
            /* 停止当前模式 */
            g_modes[g_current_mode]->stop();
            g_running = 0;
            /* 重新初始化模式 (复位参数) */
            g_modes[g_current_mode]->init();
        } else {
            /* 启动当前模式 */
            g_emergency_stop = 0;
            g_modes[g_current_mode]->init();
            g_running = 1;
        }
        break;

    case KEY_EVENT_LONG:
        /* 长按: 切换模式 (运行中自动停止并切换) */
        if (g_running) {
            g_modes[g_current_mode]->stop();
            Motor_Stop();
            g_running = 0;
        }
        g_current_mode = (g_current_mode + 1) % MODE_COUNT;
        g_modes[g_current_mode]->init();
        break;

    case KEY_EVENT_DOUBLE:
        /* 双击: 紧急停车 (切回 M0 并显示状态) */
        g_emergency_stop = 1;
        g_running = 0;
        g_modes[g_current_mode]->stop();
        Motor_Stop();
        g_current_mode = MODE_IDLE;
        g_modes[MODE_IDLE]->init();
        break;

    case KEY_EVENT_VERYLONG:
        /* 超长按: 强制回到待机调试模式 */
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

/* ============================================================================
 *  模式接口获取
 * ============================================================================ */

const ModeInterface *Mode_GetInterface(ModeID mode)
{
    if (mode >= MODE_COUNT) return NULL;
    return g_modes[mode];
}
