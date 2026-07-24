/**
 * @file    key.h
 * @brief   按键驱动 — 短按/长按/双击检测
 *
 * 硬件: PB21, 按键另一端接GND, 无外部上拉, 软件内部上拉, 按下=低电平
 * 消抖: 40ms 软件延时消抖
 * 检测:
 *   - 短按: 按下持续时间 < 500ms
 *   - 长按: 按下持续时间 500ms ~ 2000ms
 *   - 超长按: 按下持续时间 > 3000ms
 *   - 双击: 两次短按间隔 < 500ms
 */

#ifndef __KEY_H
#define __KEY_H

#include <stdint.h>
#include "ti_msp_dl_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  按键事件枚举
 * ============================================================================ */

typedef enum {
    KEY_EVENT_NONE      = 0,   /**< 无事件 */
    KEY_EVENT_SHORT     = 1,   /**< 短按 (< 500ms) */
    KEY_EVENT_LONG      = 2,   /**< 长按 (500ms ~ 2s) */
    KEY_EVENT_DOUBLE    = 3,   /**< 双击 (< 500ms 间隔) */
    KEY_EVENT_VERYLONG  = 4,   /**< 超长按 (> 3s) */
} KeyEvent;

/* ============================================================================
 *  按键状态结构体
 * ============================================================================ */

typedef struct {
    uint8_t  pressed;        /**< 当前是否按下 (1=按下) */
    uint8_t  last_state;     /**< 上次读取的电平 (消抖后) */
    uint32_t press_start_ms; /**< 按下开始时间 (ms) */
    uint32_t release_time_ms;/**< 上次释放时间 (ms, 用于双击检测) */
    uint8_t  double_armed;   /**< 双击预触发标志 */
    uint8_t  event_pending;  /**< 是否有待处理事件 */
    KeyEvent pending_event;  /**< 待处理的事件类型 */
    uint8_t  last_raw;       /**< 上一次原始电平 (用于跳变检测) */
    uint32_t stable_time;    /**< 当前 raw 电平的稳定起始时间 (ms) */
} KeyState;

/* ============================================================================
 *  时间阈值 (ms)
 * ============================================================================ */

#define KEY_DEBOUNCE_MS        40    /**< 消抖时间 */
#define KEY_SHORT_MAX_MS       500   /**< 短按最大持续时间 */
#define KEY_LONG_MIN_MS        500   /**< 长按最小持续时间 */
#define KEY_LONG_MAX_MS        5000  /**< 长按最大持续时间 (>5000=超长按) */
#define KEY_VERYLONG_MIN_MS    5000  /**< 超长按最小持续时间 (长按5s+) */
#define KEY_DOUBLE_INTERVAL_MS 400   /**< 双击最大间隔时间 */

/* ============================================================================
 *  API 函数
 * ============================================================================ */

/**
 * @brief  按键状态初始化
 * @param  ks  [out] 按键状态结构体指针
 */
void Key_Init(KeyState *ks);

/**
 * @brief  按键扫描 — 每个主循环调用 (10ms 周期)
 * @param  ks         [in/out] 按键状态
 * @param  current_ms 当前系统运行时间 (ms)
 * @return 检测到的事件类型
 *
 * 使用示例:
 *   KeyEvent ev = Key_Scan(&key_state, sys_time_ms);
 *   switch (ev) {
 *       case KEY_EVENT_SHORT:    // 启动/停止
 *       case KEY_EVENT_LONG:     // 切换模式
 *       case KEY_EVENT_DOUBLE:   // 紧急停车
 *       case KEY_EVENT_VERYLONG: // 调试模式
 *   }
 */
KeyEvent Key_Scan(KeyState *ks, uint32_t current_ms);

/**
 * @brief  读取按键当前电平 (已消抖)
 * @return 0=松开, 1=按下
 */
uint8_t Key_IsPressed(void);

#ifdef __cplusplus
}
#endif

#endif /* __KEY_H */
