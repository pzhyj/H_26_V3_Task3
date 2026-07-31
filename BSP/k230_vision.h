/**
 * @file    k230_vision.h
 * @brief   亚博智能K230视觉模块 — UART2串口通信与球位置解析
 *
 * 【硬件连接】
 *   K230模块          MSPM0G3507
 *   TX (GPIO?)   →    PA22 (UART2 RX, PINCM44)
 *   RX (GPIO?)   ←    PA21 (UART2 TX, PINCM43)
 *   GND          ↔    GND
 *   5V/3.3V      ←    板载电源 (根据K230供电要求)
 *
 * 【K230视觉模块简介】
 *   芯片: 嘉楠科技K230 (双核RISC-V 64位 + KPU AI加速)
 *   功能: 摄像头图像采集、AI目标检测、球位置坐标输出
 *   通信: UART串口, 默认波特率921600
 *
 * 【通信协议 (文本格式)】
 *   K230每帧发送一行文本, 以换行符'\n'结尾:
 *     "BALL:+012.5,+001.2\r\n"
 *     字段0  字段1   字段2
 *
 *   - 字段0: "BALL" — 帧头标识
 *   - 字段1: X轴位置 (mm), 沿摆杆方向, + = 右侧, - = 左侧
 *   - 字段2: Y轴偏移 (mm), 横向偏移, + = 前方, - = 后方
 *
 *   示例:
 *     "BALL:+012.5,+001.2\r\n"  → 球在O点右侧12.5mm, 横向偏移1.2mm
 *     "BALL:+000.0,+000.0\r\n"  → 球在中心O
 *     "BALL:-048.3,-002.1\r\n"  → 球在O点左侧48.3mm
 *     "LOST\r\n"                → 摄像头未检测到球
 *
 * 【MSPM0解析流程】
 *   1. UART2 RX中断 → 字节存入环形缓冲区
 *   2. 主循环每10ms调用 K230_Poll() → 检查缓冲区中是否有完整帧('\n')
 *   3. 提取完整帧 → 解析字段 → 更新球位置全局变量
 *   4. 超过100ms未收到新帧 → 标记数据超时
 */

#ifndef __K230_VISION_H
#define __K230_VISION_H

#include "ti_msp_dl_config.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  宏定义
 * ============================================================================ */

/** 环形缓冲区大小 (字节) — 每帧约20字节, 缓冲5帧 */
#define K230_RX_BUF_SIZE            128

/** 帧超时时间 (ms) — 超过此时间未收到完整帧则标记超时 */
#define K230_FRAME_TIMEOUT_MS       200

/** 帧最大长度 (字节) — 超过此长度的帧丢弃 */
#define K230_FRAME_MAX_LEN          64

/** 球位置有效范围 (mm) — 超出范围视为无效数据 */
#define K230_BALL_POS_MAX_MM        300
#define K230_BALL_POS_MIN_MM       -300

/* ============================================================================
 *  数据结构
 * ============================================================================ */

/** 球位置数据 */
typedef struct {
    float    pos_x_mm;       /**< X轴球位置 (mm, 沿摆杆方向) */
    float    pos_y_mm;       /**< Y轴球偏移 (mm, 横向) */
    uint8_t  valid;          /**< 数据有效标志 (1=检测到球, 0=丢失) */
    uint32_t last_update_ms; /**< 最后一次有效更新的系统时间(ms) */
    uint8_t  timeout;        /**< 超时标志 (1=超过100ms未更新) */
    uint32_t frame_count;    /**< 累计接收帧数 (调试用) */
    uint32_t error_count;    /**< 校验错误帧数 (调试用) */
} K230_BallData;

/* ============================================================================
 *  API 函数声明
 * ============================================================================ */

/**
 * @brief  K230视觉模块初始化
 * @note   初始化环形缓冲区、UART2已在SYSCFG_DL_init中初始化
 *         需要在主循环中周期性调用 K230_Poll() 处理接收数据
 */
void K230_Init(void);

/**
 * @brief  轮询处理UART2接收数据 (每10ms主循环调用)
 * @param  current_ms  当前系统运行时间 (ms)
 * @note   检查环形缓冲区, 提取完整帧并解析球位置
 *         解析结果存入全局 g_k230_ball 结构体
 */
void K230_Poll(uint32_t current_ms);

/**
 * @brief  获取最新球位置数据
 * @return K230_BallData 结构体指针 (只读)
 */
const K230_BallData* K230_GetBallData(void);

/**
 * @brief  获取球在摆杆上的X轴位置
 * @return X位置 (mm), 正=右, 负=左
 */
float K230_GetBallX(void);

/**
 * @brief  球是否被检测到
 * @return 1=检测到, 0=丢失/超时
 */
uint8_t K230_IsBallDetected(void);

/**
 * @brief  发送命令到K230 (可选功能)
 * @param  cmd  命令字符串 (以'\n'结尾)
 * @note   可用于切换K230模式、校准等
 */
void K230_SendCommand(const char *cmd);

#ifdef __cplusplus
}
#endif

#endif /* __K230_VISION_H */
