/**
 * @file    mode_manager.h
 * @brief   模式管理器 — 按键控制模式切换/启停/紧急停车
 */

#ifndef __MODE_MANAGER_H
#define __MODE_MANAGER_H

#include "mode_common.h"
#include "../BSP/key.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  模式管理器初始化
 */
void ModeMgr_Init(void);

/**
 * @brief  处理按键事件
 * @param  event  按键事件类型
 *
 * 事件映射:
 *   SHORT     → 启动/停止当前模式
 *   LONG      → 切换到下一个模式
 *   DOUBLE    → 紧急停车
 *   VERYLONG  → 进入传感器调试模式
 */
void ModeMgr_HandleKey(KeyEvent event);

/**
 * @brief  获取当前模式名称 (LCD 显示用)
 */
const char *ModeMgr_GetName(void);

/**
 * @brief  检查当前模式是否运行中
 * @return 1=运行中, 0=已停止
 */
uint8_t ModeMgr_IsRunning(void);

/**
 * @brief  设置当前模式运行状态
 * @param  running  1=运行, 0=停止
 * @note   模式完成后由 main.c 调用, 将运行状态置为停止
 */
void ModeMgr_SetRunning(uint8_t running);

#ifdef __cplusplus
}
#endif

#endif /* __MODE_MANAGER_H */
