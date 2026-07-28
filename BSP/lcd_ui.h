/**
 * @file    lcd_ui.h
 * @brief   LCD UI 辅助函数 — 现代化卡片式界面组件
 *
 * 【设计理念】
 *   在 ST7735S 128×160 1.8寸 TFT 上构建仿手机 APP 的轻量 UI 框架。
 *   所有函数内部做边界保护, 确保内容不超出屏幕。
 *
 * 【布局体系】
 *   标题栏: Y=0~17 (18px 高, 深蓝底白字)
 *   数据区: Y=18~143 (126px 可用, 每行 18px → 最多 7 行数据)
 *   状态栏: Y=144~159 (16px 高, 浅灰底黑字, 操作提示)
 *
 * 【颜色体系】
 *   - 背景: 浅灰白 (柔和不刺眼)
 *   - 卡片: 纯白 (与背景形成层次)
 *   - 标题栏: 深蓝底白字
 *   - 强调: 青/绿/红 按语义使用
 */

#ifndef __LCD_UI_H
#define __LCD_UI_H

#include <stdint.h>
#include "lcd_st7735s.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  UI 色彩常量
 * ============================================================================ */

/** 页面背景色 — 浅灰白, 比纯白柔和, 减少视觉疲劳 (≈ #EFEFEF) */
#define UI_BG          0xEF5D

/** 卡片背景色 — 纯白, 与页面背景形成层次对比 */
#define UI_CARD_BG     0xFFFF

/** 标题栏背景色 — 深蓝, 醒目但不刺眼 (≈ #1B3A5C) */
#define UI_HEADER_BG   0x0197

/** 标题栏/状态栏文字 — 纯白, 深底上最高对比度 */
#define UI_HEADER_TEXT 0xFFFF

/** 主文字 — 纯黑, 白底上最高对比度保证可读性 */
#define UI_TEXT        0x0000

/** 次要文字 — 深灰, 用于标签/单位/次要信息 (≈ #636363) */
#define UI_TEXT_DIM    0x632C

/** 分隔线颜色 — 浅灰, 卡片内分区 */
#define UI_DIVIDER     0xD69A

/** 强调色-青色 — 运行状态、连接指示 */
#define UI_ACCENT      0x07FF

/** 强调色-绿色 — OK/正常/成功 */
#define UI_GREEN       0x07E0

/** 强调色-红色 — 错误/急停/警告 */
#define UI_RED         0xF800

/** 强调色-蓝色 — 航向/目标角度信息 */
#define UI_BLUE        0x001F

/** 强调色-橙色 — 转弯/特殊状态 */
#define UI_ORANGE      0xFD20

/** 进度条背景 — 浅灰, 进度条未填充部分 */
#define UI_PROGRESS_BG 0xD69A

/* ============================================================================
 *  UI 布局常量
 * ============================================================================ */

/** 标题栏高度 (px) — 深蓝底的顶部条 */
#define UI_HEADER_H     18

/** 状态栏高度 (px) — 底部操作提示条 */
#define UI_STATUSBAR_H  16

/** 数据区起始 Y — 标题栏下方 */
#define UI_DATA_Y       18

/** 数据区结束 Y — 状态栏上方 (160-16=144) */
#define UI_DATA_END     144

/** 卡片内边距 (px) — 文字到卡片边缘的距离 */
#define UI_CARD_PAD     4

/** 行高 (px) — 8×16 字体的标准行间距 */
#define UI_ROW_H        18

/* ============================================================================
 *  UI 辅助函数
 * ============================================================================ */

/**
 * @brief  清屏为浅灰背景 — 替代 LCD_Clear(WHITE)
 * @note   所有模式 init() 的第一步应该是调用此函数
 */
void UI_ClearScreen(void);

/**
 * @brief  绘制标题栏 — 深蓝底白字, 18px 高
 * @param  title    标题文字 (居中显示)
 * @param  running  1=运行中(青色菱形), 0=停止(灰色方块)
 *
 * 布局: [icon] TITLE          ← 深蓝底 18px 全宽
 */
void UI_DrawHeader(const char *title, uint8_t running);

/**
 * @brief  绘制进度条 — 水平方向填充
 * @param  y        Y 坐标
 * @param  progress 进度比例 (0.0 ~ 1.0)
 * @param  color    填充颜色
 *
 * 原理: 用两个 LCD_Fill 实现 — 先画背景(全宽), 再画填充(按比例)
 * 高度固定为 4px
 */
void UI_DrawProgressBar(uint16_t y, float progress, uint16_t color);

/**
 * @brief  绘制底部状态栏 — 操作提示
 * @param  hint  提示文字 (如 "[●]STOP  [■]NEXT")
 *
 * 布局: 浅灰底 16px 全宽, 黑字
 */
void UI_DrawStatusBar(const char *hint);

/**
 * @brief  绘制水平分隔线 — 1px 细线
 * @param  y  Y 坐标
 */
void UI_DrawDivider(uint16_t y);

/**
 * @brief  在指定位置显示一行数据 (标签: 值)
 * @param  y     Y 坐标
 * @param  label 标签文字 (如 "Spd L")
 * @param  value 值文字 (如 "68.2 cm/s")
 *
 * 格式: LABEL: VALUE
 * 在 128px 宽屏幕中, label 占约 40%, value 占约 60%
 */
void UI_DrawDataRow(uint16_t y, const char *label, const char *value);

/**
 * @brief  在指定位置显示带颜色的数据行
 * @param  y          Y 坐标
 * @param  label      标签文字
 * @param  value      值文字
 * @param  val_color  值的颜色 (用于状态指示)
 */
void UI_DrawDataRowEx(uint16_t y, const char *label, const char *value,
    uint16_t val_color);

#ifdef __cplusplus
}
#endif

#endif /* __LCD_UI_H */
