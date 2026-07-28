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
#define GRAY    0x8410        /* 50%灰 (RGB565: R=16,G=32,B=16) */

/* ============================================================================
 *  LCD 边界保护宏
 * ============================================================================
 * 所有 LCD_ShowString / LCD_Fill 调用都应使用这些宏确保不超出 128×160 边界。
 *
 * @note   LCD_HEIGHT=160, LCD_WIDTH=128 (定义在 BSP/lcd_st7735s.h)
 *         8×16 字体每个字符 8px 宽、16px 高 → 最多 16 列 × 10 行
 *         有效 Y 范围: 0~144 (144=160-16, 最后一行字高 16px)
 */
#define LCD_H           160     /* LCD 高度 */
#define LCD_W           128     /* LCD 宽度 */
#define FONT_H          16      /* 字体高度 (8x16) */
#define LCD_MAX_Y       (LCD_H - FONT_H)  /* 最大 Y 坐标 = 144 */
#define CLAMP_Y(y)      ((y) < LCD_MAX_Y ? (y) : LCD_MAX_Y)
#define CLAMP_X(x)      ((x) < LCD_W ? (x) : (LCD_W - 1))

/* ============================================================================
 *  模式枚举
 * ============================================================================ */

typedef enum {
    MODE_IDLE          = 0,   /**< M0: 待机调试 */
    MODE_STRAIGHT      = 1,   /**< M1: 直线行驶 (科目二) */
    MODE_TRACE         = 2,   /**< M2: 灰度巡线 (长方形120×90cm) */
    MODE_TURN_TEST     = 3,   /**< M3: 原地转弯测试 (90°/180°/360°) */
    MODE_SQUARE        = 4,   /**< M4: 正方形轨迹 3 圈 */
    MODE_ANGLE_MEMORY  = 5,   /**< M5: 角度记忆 + 自动回正 */
    MODE_POS_MEMORY    = 6,   /**< M6: 位置记忆 + 自动回原点 */
    MODE_CIRCLE        = 7,   /**< M7: 圆弧行驶 3 圈 + LED 指示 */
    MODE_BACK_FORTH    = 8,   /**< M8: 前进后退 100cm × 3 */
    MODE_PWM_CAL       = 9,   /**< M9: PWM 线性模型标定 */
    MODE_SPEED_PLOT    = 10,  /**< M10: 速度曲线+UART调参 */
    MODE_COUNT         = 11,  /**< 模式总数 */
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
