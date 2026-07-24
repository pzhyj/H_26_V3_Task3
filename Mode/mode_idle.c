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
    int16_t rpm_l, rpm_r;
    int32_t dist_l, dist_r;

    /* 速度估算: PWM / 10 ≈ RPM (粗略) */
    rpm_l = g_pwm_left / 10;
    rpm_r = g_pwm_right / 10;
    dist_l = g_enc_left_pulses * 54 / 100;   /* pulse × 0.544mm ≈ cm */
    dist_r = g_enc_right_pulses * 54 / 100;

    /* 第1行: 模式名 + 运行状态 */
    if (g_emergency_stop) {
        LCD_ShowString(0, 0, "M0:IDLE [E-STOP!]", RED, WHITE);
    } else if (ModeMgr_IsRunning()) {
        LCD_ShowString(0, 0, "M0:IDLE [RUN]   ", BLACK, WHITE);
    } else {
        LCD_ShowString(0, 0, "M0:IDLE [STOP]  ", BLACK, WHITE);
    }

    /* 第2行: 编码器脉冲 */
    snprintf(g_lcd_buf, 32, "L_p:%5d R:%5d",
        (int)g_enc_left_pulses, (int)g_enc_right_pulses);
    LCD_ShowString(0, 16, g_lcd_buf, BLACK, WHITE);

    /* 第3行: 距离 */
    snprintf(g_lcd_buf, 32, "Dist L:%3d R:%3d cm",
        (int)dist_l, (int)dist_r);
    LCD_ShowString(0, 32, g_lcd_buf, BLACK, WHITE);

    /* 第4行: 灰度传感器 */
    Grayscale_Visualize(g_gs_values, line_buf);
    snprintf(g_lcd_buf, 32, "GS:%s E:%4d", line_buf, (int)g_gs_position);
    LCD_ShowString(0, 48, g_lcd_buf, BLACK, WHITE);

    /* 第5行: 陀螺仪 Yaw/Pitch/Roll */
    snprintf(g_lcd_buf, 32, "Y%+4.0f P%+4.0f R%+4.0f",
        g_yaw, g_pitch, g_roll);
    LCD_ShowString(0, 64, g_lcd_buf, BLACK, WHITE);

    /* 第6行: PWM 输出 */
    snprintf(g_lcd_buf, 32, "PWM L:%3d R:%3d",
        (int)g_pwm_left, (int)g_pwm_right);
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
