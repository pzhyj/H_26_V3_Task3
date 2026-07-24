/**
 * @file    mode_common.h
 * @brief   模式公共接口 — 所有模式统一遵循
 */

#ifndef __MODE_COMMON_H
#define __MODE_COMMON_H

#include <stdint.h>
#include <stdio.h>
#include "../BSP/lcd_st7735s.h"
#include "../BSP/motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- LCD 颜色便捷别名 ---- */
#define BLACK   LCD_COLOR_BLACK
#define WHITE   LCD_COLOR_WHITE
#define RED     LCD_COLOR_RED
#define GREEN   LCD_COLOR_GREEN
#define BLUE    LCD_COLOR_BLUE
#define YELLOW  LCD_COLOR_YELLOW

/* ============================================================================
 *  模式枚举
 * ============================================================================ */

typedef enum {
    MODE_IDLE          = 0,   /**< M0: 待机调试 */
    MODE_STRAIGHT      = 1,   /**< M1: 直线行驶 (科目二) */
    MODE_RIGHT_ANGLE   = 2,   /**< M2: 直角转弯 (科目二) */
    MODE_S_CURVE       = 3,   /**< M3: S弯曲线行驶 (科目二) */
    MODE_REVERSE_PARK  = 4,   /**< M4: 倒车入库 (科目二) */
    MODE_PRECISE_STOP  = 5,   /**< M5: 定点停车 (科目二) */
    MODE_LINE_TRACK    = 6,   /**< M6: 循迹巡航 (科目三) */
    MODE_LANE_CHANGE   = 7,   /**< M7: 变道超车 (科目三) */
    MODE_COMBINED      = 8,   /**< M8: 综合路考 (科目二+三) */
    MODE_COUNT         = 9,   /**< 模式总数 */
} ModeID;

/* ============================================================================
 *  模式接口结构体
 * ============================================================================ */

typedef struct {
    /**
     * @brief  模式初始化 (进入模式时调用一次)
     */
    void (*init)(void);

    /**
     * @brief  模式更新 (每 10ms 调用一次)
     * @param  dt  时间间隔 (秒, 通常 0.01)
     */
    void (*update)(float dt);

    /**
     * @brief  判断模式是否完成
     * @return 1=已完成, 0=运行中
     */
    uint8_t (*is_done)(void);

    /**
     * @brief  模式停止 (退出模式或紧急停车时调用)
     */
    void (*stop)(void);

    /**
     * @brief  模式显示名称 (LCD 第一行)
     */
    const char *name;
} ModeInterface;

/* ============================================================================
 *  全局状态 (所有模式共享)
 * ============================================================================ */

/** 当前活动模式 ID */
extern ModeID g_current_mode;

/** 系统运行时间 (ms), 由 SysTick 累计 */
extern volatile uint32_t g_sys_time_ms;

/** 紧急停车标志 */
extern volatile uint8_t g_emergency_stop;

/* ============================================================================
 *  传感器数据缓存 (10ms 更新一次, 所有模式读取)
 * ============================================================================ */

/** 灰度传感器数据 */
extern uint16_t g_gs_values[8];
extern int16_t  g_gs_position;
extern uint8_t  g_gs_line_detected;
extern uint8_t  g_gs_line_count;

/** MPU6050 姿态角 (度) */
extern float g_yaw;
extern float g_pitch;
extern float g_roll;

/** 编码器累计脉冲 (由 ISR 更新) */
extern volatile int32_t g_enc_left_pulses;
extern volatile int32_t g_enc_right_pulses;

/** 编码器增量 (由 main 循环每 10ms 更新, 模式层消费) */
extern volatile int32_t g_enc_left_delta;
extern volatile int32_t g_enc_right_delta;

/** 电机当前 PWM */
extern int16_t g_pwm_left;
extern int16_t g_pwm_right;

/** 运行指示灯闪烁计数器 */
extern uint8_t g_led_counter;

/* ============================================================================
 *  获取模式接口
 * ============================================================================ */

const ModeInterface *Mode_GetInterface(ModeID mode);

#ifdef __cplusplus
}
#endif

#endif /* __MODE_COMMON_H */
