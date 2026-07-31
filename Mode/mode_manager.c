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
extern const ModeInterface mode_balance;
extern const ModeInterface mode_stepper_test;

static const ModeInterface *g_modes[MODE_COUNT] = {
    &mode_idle,              /* M0: 待机仪表盘 */
    &mode_straight,          /* M1: 直线行驶 */
    &mode_line_track,        /* M2: 循线一圈 (H题Task2) */
    &mode_balance,           /* M3: 静态控球 (H题Task3) */
    &mode_stepper_test,      /* M4: 步进电机功能验证 */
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
    /* ---- M4步进电机测试模式: 特殊按键映射 ---- */
    if (g_current_mode == MODE_STEPPER_TEST && g_running) {
        extern void StepperTest_NextItem(void);
        extern void StepperTest_PrevItem(void);

        switch (event) {
        case KEY_EVENT_SHORT:
            StepperTest_NextItem();   /* 短按 → 下一个测试项 */
            return;
        case KEY_EVENT_LONG:
            StepperTest_PrevItem();   /* 长按 → 上一个测试项 */
            return;
        case KEY_EVENT_DOUBLE:
            /* 双击 → 紧急停止并退出到M0 */
            g_modes[MODE_STEPPER_TEST]->stop();
            Motor_Stop();
            g_running = 0;
            g_current_mode = MODE_IDLE;
            g_modes[MODE_IDLE]->init();
            return;
        case KEY_EVENT_VERYLONG:
            /* 超长按 → 切换到下一个模式 */
            g_modes[g_current_mode]->stop();
            Motor_Stop();
            g_running = 0;
            g_current_mode = (g_current_mode + 1) % MODE_COUNT;
            g_modes[g_current_mode]->init();
            return;
        default:
            return;
        }
    }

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
