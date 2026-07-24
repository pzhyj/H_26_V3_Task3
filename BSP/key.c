/**
 * @file    key.c
 * @brief   按键驱动实现 — 短按/长按/双击检测
 */

#include "key.h"
#include "delay.h"

/* ============================================================================
 *  API 实现
 * ============================================================================ */

/**
 * @brief  初始化按键状态
 */
void Key_Init(KeyState *ks)
{
    ks->pressed         = 0;
    ks->last_state      = 0;
    ks->press_start_ms  = 0;
    ks->release_time_ms = 0;
    ks->double_armed    = 0;
    ks->event_pending   = 0;
    ks->pending_event   = KEY_EVENT_NONE;
    ks->last_raw        = 0;
    ks->stable_time     = 0;
}

/**
 * @brief  读取按键当前电平 (带消抖)
 */
uint8_t Key_IsPressed(void)
{
    uint8_t raw1, raw2;

    raw1 = DL_GPIO_readPins(KEY_PORT, KEY_PIN) ? 0 : 1;  /* 按下=GND, 翻转 */
    delay_ms(KEY_DEBOUNCE_MS / 2);
    raw2 = DL_GPIO_readPins(KEY_PORT, KEY_PIN) ? 0 : 1;

    return (raw1 && raw2) ? 1 : 0;
}

/**
 * @brief  按键扫描状态机 (带 40ms 消抖)
 *
 * 消抖策略:
 *   - 电平跳变时，记录跳变时刻，但冻结状态机
 *   - 电平稳定 40ms 后，状态机恢复运作
 *   - 机械按键典型抖动 5-20ms，40ms 窗口足够覆盖
 *
 * 状态转换:
 *   IDLE → 按下检测 (消抖后) → PRESSED → 释放检测 → 判断短按/长按 → IDLE
 *                                                              → 等待双击
 *
 * 每个调用周期 (10ms) 执行一次:
 *   1. 读取按键原始电平
 *   2. 消抖检查 (40ms 稳定窗口)
 *   3. 检测边沿 (上升沿=按下, 下降沿=释放)
 *   4. 计算按下持续时间
 *   5. 在释放时判断事件类型
 *   6. 检测双击间隔
 */
KeyEvent Key_Scan(KeyState *ks, uint32_t current_ms)
{
    uint8_t raw_state;
    KeyEvent result = KEY_EVENT_NONE;

    /* ---- 第1步: 读取原始电平 ---- */
    raw_state = DL_GPIO_readPins(KEY_PORT, KEY_PIN) ? 0 : 1;  /* 按下=GND, 翻转后 1=按下 */

    /* ---- 第2步: 消抖 — 跳变后需稳定 40ms ---- */
    if (raw_state != ks->last_raw) {
        /* 电平变化: 记录新值, 重置稳定计时器 */
        ks->last_raw    = raw_state;
        ks->stable_time = current_ms;
        return KEY_EVENT_NONE;  /* 冻结状态机, 等待稳定 */
    }
    if (current_ms - ks->stable_time < 40) {
        /* 尚未稳定满 40ms, 继续冻结 */
        return KEY_EVENT_NONE;
    }
    /* raw_state 已稳定 40ms+, 可以信任 */

    /* ---- 第3步: 检测上升沿 (按下) ---- */
    if (raw_state == 1 && ks->last_state == 0) {
        ks->pressed        = 1;
        ks->press_start_ms = current_ms;
        ks->last_state     = 1;
    }

    /* ---- 第4步: 持续按下中 ---- */
    else if (raw_state == 1 && ks->last_state == 1) {
        /* 检测超长按 (持续 > 3s, 且尚未触发) */
        uint32_t hold_time = current_ms - ks->press_start_ms;
        if (hold_time >= KEY_VERYLONG_MIN_MS && !ks->event_pending) {
            ks->event_pending = 1;
            ks->pending_event = KEY_EVENT_VERYLONG;
        }
    }

    /* ---- 第5步: 检测下降沿 (释放) ---- */
    else if (raw_state == 0 && ks->last_state == 1) {
        uint32_t hold_time = current_ms - ks->press_start_ms;
        ks->pressed    = 0;
        ks->last_state = 0;

        /* 判断按下时长 → 事件类型 */
        if (hold_time < KEY_SHORT_MAX_MS) {
            /* 短按: 检查是否为双击 */
            uint32_t since_last = current_ms - ks->release_time_ms;

            if (ks->double_armed && since_last < KEY_DOUBLE_INTERVAL_MS) {
                /* 双击确认 */
                ks->double_armed = 0;
                result = KEY_EVENT_DOUBLE;
            } else {
                /* 首次短按: 预触发, 等待可能的第二次 */
                ks->double_armed = 1;
                ks->release_time_ms = current_ms;
                /* 不立即返回, 等待 500ms 确认是否为双击 */
            }
        } else if (hold_time >= KEY_LONG_MIN_MS && hold_time < KEY_LONG_MAX_MS) {
            result = KEY_EVENT_LONG;
            ks->double_armed = 0;
        } else if (hold_time >= KEY_VERYLONG_MIN_MS) {
            result = KEY_EVENT_VERYLONG;
            ks->double_armed = 0;
        }
    }

    /* ---- 第6步: 松开状态 — 检查双击超时 ---- */
    else if (raw_state == 0 && ks->last_state == 0) {
        if (ks->double_armed) {
            uint32_t since_last = current_ms - ks->release_time_ms;
            if (since_last >= KEY_DOUBLE_INTERVAL_MS) {
                /* 双击超时 → 确认为单次短按 */
                ks->double_armed = 0;
                result = KEY_EVENT_SHORT;
            }
        }
    }

    /* ---- 返回挂起的事件 (超长按: 在释放前已判断出) ---- */
    if (ks->event_pending && result == KEY_EVENT_NONE) {
        ks->event_pending = 0;
        result = ks->pending_event;
    }

    /* 记录本次消抖后的电平, 供下次边沿检测 */
    ks->last_state = raw_state;
    return result;
}
