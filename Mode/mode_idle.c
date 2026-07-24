/**
 * @file    mode_idle.c
 * @brief   M0: 待机调试模式 — LCD显示全部传感器实时数据
 */

#include "mode_common.h"
#include "mode_manager.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/grayscale.h"
#include "../BSP/mpu6050.h"
#include "../BSP/motor.h"

/* ---- 显示辅助 ---- */
static char g_lcd_buf[32];
extern uint8_t g_last_key_event;  /* main.c, 最近按键事件+1, 0=无 */

static void _DrawIdleScreen(void)
{
    char line_buf[9];

    /* 第1行: 模式名 + 运行状态 */
    if (g_emergency_stop) {
        LCD_ShowString(0, 0, "M0:IDLE [E-STOP!]", RED, WHITE);
    } else if (ModeMgr_IsRunning()) {
        LCD_ShowString(0, 0, "M0:IDLE [RUN]   ", BLACK, WHITE);
    } else {
        LCD_ShowString(0, 0, "M0:IDLE [STOP]  ", BLACK, WHITE);
    }

    /* 第2行: 编码器脉冲 — 左轮 */
    snprintf(g_lcd_buf, 32, "EncL:%+5d B:%d",
        (int)g_enc_left_delta,
        DL_GPIO_readPins(GPIOA, ENCODER_A_DIR_PIN) ? 1 : 0);
    LCD_ShowString(0, 16, g_lcd_buf, BLACK, WHITE);

    /* 第3行: 编码器脉冲 — 右轮 */
    snprintf(g_lcd_buf, 32, "EncR:%+5d B:%d",
        (int)g_enc_right_delta,
        DL_GPIO_readPins(GPIOA, ENCODER_B_DIR_PIN) ? 1 : 0);
    LCD_ShowString(0, 32, g_lcd_buf, BLACK, WHITE);

    /* 第4行: 灰度传感器 */
    Grayscale_Visualize(g_gs_values, line_buf);
    snprintf(g_lcd_buf, 32, "GS:%s P:%4d", line_buf, (int)g_gs_position);
    LCD_ShowString(0, 48, g_lcd_buf, BLACK, WHITE);

    /* 第5行: 陀螺仪 Yaw/Pitch */
    snprintf(g_lcd_buf, 32, "Y%+5.0f P%+5.0f",
        g_yaw, g_pitch);
    LCD_ShowString(0, 64, g_lcd_buf, BLACK, WHITE);

    /* 第6行: PWM + 距离 */
    snprintf(g_lcd_buf, 32, "PWM:%3d/%3d D:%4d",
        (int)g_pwm_left, (int)g_pwm_right,
        (int)((g_enc_left_delta + g_enc_right_delta) * 54 / 100));
    LCD_ShowString(0, 80, g_lcd_buf, BLACK, WHITE);

    /* 第7行: MPU6050 状态 */
    snprintf(g_lcd_buf, 32, "MPU6050:%s", mpu6050_ready ? "OK" : "NO");
    LCD_ShowString(0, 96, g_lcd_buf, mpu6050_ready ? BLACK : RED, WHITE);

    /* 第8行: 按键调试 — raw/event/mode/run */
    {
        uint8_t raw = DL_GPIO_readPins(KEY_PORT, KEY_PIN) ? 0 : 1;  /* 按下=GND */
        uint8_t run = ModeMgr_IsRunning();
        snprintf(g_lcd_buf, 32, "K:%d Ev:%d M:%d R:%d   ",
            raw, (int)g_last_key_event, (int)g_current_mode, (int)run);
        LCD_ShowString(0, 112, g_lcd_buf, BLACK, WHITE);
    }

    /* 第9行: 按键事件名称 */
    {
        static const char *ev_names[] = {"NONE","SHRT","LONG","DOUB","VLON"};
        uint8_t idx = g_last_key_event;
        const char *nm = (idx >= 1 && idx <= 4) ? ev_names[idx] : ev_names[0];
        snprintf(g_lcd_buf, 32, "LastEv:%s          ", nm);
        LCD_ShowString(0, 128, g_lcd_buf, BLACK, WHITE);
    }

    /* 第10行: 状态栏 (急停 / 正常) */
    if (g_emergency_stop) {
        LCD_ShowString(0, 144, "!!! E-STOP !!!   ", RED, WHITE);
    } else {
        LCD_ShowString(0, 144, "--- IDLE MODE --- ", BLACK, WHITE);
    }
}

/* ============================================================================
 *  ModeInterface 实现
 * ============================================================================ */

static void init(void)
{
    Motor_Stop();
    LCD_Clear(WHITE);
}

static uint8_t is_done(void)
{
    return 0;  /* M0 永不结束 */
}

static void stop(void)
{
    Motor_Stop();
}

static void update(float dt)
{
    (void)dt;
    /* 5Hz 刷新 (每 200ms), 减少闪烁 */
    static uint8_t refresh_cnt = 0;
    if (++refresh_cnt >= 20) {
        refresh_cnt = 0;
        _DrawIdleScreen();
    }
}

const ModeInterface mode_idle = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M0:IDLE",
};
