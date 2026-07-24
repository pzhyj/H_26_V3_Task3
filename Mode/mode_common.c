/**
 * @file    mode_common.c
 * @brief   模式管理器专用全局状态 (其他传感器全局变量在 main.c 中定义)
 */

#include "mode_common.h"

/* 模式管理器状态 (仅此文件定义, main.c 通过 extern 使用) */
ModeID            g_current_mode    = MODE_IDLE;
volatile uint8_t  g_emergency_stop  = 0;
uint8_t           g_led_counter     = 0;
