/**
 * @file    lcd_ui.c
 * @brief   LCD UI 辅助函数实现 — 现代化卡片式界面组件
 *
 * 【实现说明】
 *   所有 UI 函数基于 ST7735S 的 LCD_Fill / LCD_ShowString 构建。
 *   不引入额外的帧缓冲或复杂图形, 保持代码量小、执行快速。
 *   每个函数都做了 LCD 边界检查, 确保不超出 128×160 范围。
 */

#include "lcd_ui.h"
#include <string.h>   /* strlen */

/* ============================================================================
 *  内部辅助
 * ============================================================================ */

/**
 * @brief  安全地在(y)位置显示字符串, 自动边界检查
 * @return 实际使用的 Y (如果超出边界则跳过显示)
 */
static uint16_t _ShowStrSafe(uint16_t x, uint16_t y, const char *str,
    uint16_t fg, uint16_t bg)
{
    if (y < LCD_HEIGHT - 16 && x < LCD_WIDTH) {
        LCD_ShowString(x, y, str, fg, bg);
    }
    return y;
}

/* ============================================================================
 *  API 实现
 * ============================================================================ */

void UI_ClearScreen(void)
{
    LCD_Fill(0, 0, LCD_WIDTH, LCD_HEIGHT, UI_BG);
}

void UI_DrawHeader(const char *title, uint8_t running)
{
    /* 标题栏背景 — 全宽 18px 深蓝色 */
    LCD_Fill(0, 0, LCD_WIDTH, UI_HEADER_H, UI_HEADER_BG);

    /* 运行状态图标: 左侧 12px 宽区域
     * 运行中=青色方块, 停止=灰色方块 */
    if (running) {
        LCD_Fill(2, 3, 10, 12, UI_ACCENT);  /* 青色 ▶ 形状 */
    } else {
        LCD_Fill(2, 4, 10, 10, UI_TEXT_DIM); /* 灰色 ■ 形状 */
    }

    /* 标题文字 — 从图标右侧开始, 最多 14 个字符 */
    _ShowStrSafe(16, 1, title, UI_HEADER_TEXT, UI_HEADER_BG);
}

void UI_DrawProgressBar(uint16_t y, float progress, uint16_t color)
{
    uint16_t bar_w = LCD_WIDTH - 8;  /* 两侧各留 4px 边距 */
    uint16_t bar_h = 4;
    uint16_t bar_x = 4;

    /* 检查边界 */
    if (y + bar_h > LCD_HEIGHT) return;

    /* 钳位 progress */
    if (progress < 0.0f) progress = 0.0f;
    if (progress > 1.0f) progress = 1.0f;

    /* 背景条 (全宽, 浅灰色) */
    LCD_Fill(bar_x, y, bar_w, bar_h, UI_PROGRESS_BG);

    /* 填充条 (按比例, 指定颜色) */
    uint16_t fill_w = (uint16_t)((float)bar_w * progress);
    if (fill_w > 0) {
        LCD_Fill(bar_x, y, fill_w, bar_h, color);
    }
}

void UI_DrawStatusBar(const char *hint)
{
    uint16_t bar_y = LCD_HEIGHT - UI_STATUSBAR_H;  /* 144 */

    /* 状态栏背景 */
    LCD_Fill(0, bar_y, LCD_WIDTH, UI_STATUSBAR_H, UI_DIVIDER);

    /* 提示文字 */
    _ShowStrSafe(0, bar_y, hint, UI_TEXT, UI_DIVIDER);
}

void UI_DrawDivider(uint16_t y)
{
    /* 1px 分割线 — 用 LCD_Fill 画一条细线 */
    if (y < LCD_HEIGHT) {
        LCD_Fill(4, y, LCD_WIDTH - 8, 1, UI_DIVIDER);
    }
}

void UI_DrawDataRow(uint16_t y, const char *label, const char *value)
{
    /* 边界检查 */
    if (y >= LCD_HEIGHT - 16) return;

    char buf[32];
    uint8_t label_len = (uint8_t)strlen(label);

    /* 格式: "LABEL" 左对齐 (前 64px), "VALUE" 右对齐 (后 64px)
     * 用空格填充中间区域 */
    uint8_t i;
    uint8_t buf_idx = 0;
    for (i = 0; i < label_len && buf_idx < 31; i++) {
        buf[buf_idx++] = label[i];
    }

    /* 填充空格到中间分隔位置 (约 8 个字符位置) */
    while (buf_idx < 8) {
        buf[buf_idx++] = ' ';
    }

    /* 追加值 */
    uint8_t val_len = (uint8_t)strlen(value);
    for (i = 0; i < val_len && buf_idx < 31; i++) {
        buf[buf_idx++] = value[i];
    }
    buf[buf_idx] = '\0';

    /* 在统一背景色上绘制 */
    LCD_ShowString(0, y, buf, UI_TEXT, UI_BG);
}

void UI_DrawDataRowEx(uint16_t y, const char *label, const char *value,
    uint16_t val_color)
{
    /* 边界检查 */
    if (y >= LCD_HEIGHT - 16) return;

    /* 先绘制标签 (固定颜色) */
    LCD_ShowString(0, y, label, UI_TEXT_DIM, UI_BG);

    /* 在标签后绘制值 (自定义颜色) */
    uint8_t label_px = (uint8_t)strlen(label) * 8;  /* 8px per char */
    if (label_px < LCD_WIDTH) {
        LCD_ShowString(label_px, y, value, val_color, UI_BG);
    }
}
