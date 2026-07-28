/**
 * @file    mode_idle.c
 * @brief   M0: 待机调试 — 全面仪表盘 LCD 显示 (128×160, 1.8寸)
 *
 * 设计: 浅色实用风, 全面展示所有传感器数据和控制状态
 * 布局: 标题栏(18px) + 12行数据(每行12px间距) + 状态栏(16px)
 *       充分利用 160px 高度, 每行紧凑但清晰
 *
 * 刷新率: 5Hz (200ms) — 保证流畅同时降低 SPI 开销
 */

#include "mode_common.h"
#include "mode_manager.h"
#include "../BSP/lcd_ui.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include "../BSP/motor.h"
#include "../BSP/encoder.h"
#include "../BSP/grayscale.h"

/* ---- 显示缓冲 ---- */
static char g_buf[32];
extern uint8_t g_last_key_event;

/* ---- 累计脉冲 (不清零) ---- */
static int32_t g_cumul_left  = 0;
static int32_t g_cumul_right = 0;

static void init(void)
{
    g_cumul_left  = 0;
    g_cumul_right = 0;

    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;

    UI_ClearScreen();
    UI_DrawHeader("SMART CAR", 0);
    UI_DrawStatusBar("[●]START [■]NEXT");
}

static void update(float dt)
{
    (void)dt;  /* M0 不依赖精确 dt */

    /* 累计编码器脉冲 */
    g_cumul_left  += g_enc_left_delta;
    g_cumul_right += g_enc_right_delta;

    /* ---- LCD 刷新 (每 200ms) ---- */
    static uint8_t tick = 0;
    if (++tick >= 20) {
        tick = 0;

        uint16_t y;
        extern volatile uint8_t mpu6050_ready;

        /*
         *  布局设计 (Y 坐标):
         *    Y=18  Spd  L:68.2 R:67.8 cm/s   编码器实时速度
         *    Y=28  PWM  L:680  R:687 (0-999)  电机PWM输出
         *    Y=38  Dist L:100 R: 98 mm        编码器累计距离
         *    Y=48  Enc  L:12345 R:12340       编码器累计脉冲
         *    Y=58  Yaw +2.3 P -1.0 R +0.5     MPU6050姿态角
         *    Y=68  GZ: +0.12 dps  T:+35 C     Z轴角速率+温度
         *    Y=78  Gray ######## Pos:+15      八路灰度可视化+线位置
         *    Y=88  GS OK Line:3ch             线检测状态+黑通道数
         *    Y=98  MPU:OK Key:0 M:0           传感器状态+按键
         *    Y=108 Bat:7.4V Run:0 Emg:0       电源+运行状态
         *    Y=118 Tot   0.00 m               累计里程(米)
         *    Y=128 LRat 1.01                  左右轮脉冲比(动力诊断)
         */

        /* 速度行 */
        y = 18;
        snprintf(g_buf, 32, "Spd  L:%5.1f R:%5.1f",
            (float)g_enc_left_delta * ROBOT_MM_PER_PULSE / 10.0f / 0.01f,
            (float)g_enc_right_delta * ROBOT_MM_PER_PULSE / 10.0f / 0.01f);
        LCD_ShowString(0, y, g_buf, UI_TEXT, UI_BG);

        /* PWM 行 */
        y = 28;
        snprintf(g_buf, 32, "PWM  L:%3d  R:%3d     ",
            (int)g_pwm_left, (int)g_pwm_right);
        LCD_ShowString(0, y, g_buf, UI_TEXT, UI_BG);

        /* 编码器累计距离 */
        y = 38;
        snprintf(g_buf, 32, "Dist L:%4d R:%4d mm ",
            (int)((float)g_cumul_left * ROBOT_MM_PER_PULSE),
            (int)((float)g_cumul_right * ROBOT_MM_PER_PULSE));
        LCD_ShowString(0, y, g_buf, UI_TEXT, UI_BG);

        /* 编码器累计脉冲 */
        y = 48;
        snprintf(g_buf, 32, "Enc  L:%6d R:%-6d",
            (int)g_cumul_left, (int)g_cumul_right);
        LCD_ShowString(0, y, g_buf, UI_TEXT_DIM, UI_BG);

        /* MPU6050 姿态角 */
        y = 58;
        snprintf(g_buf, 32, "Yaw%+6.1f P%+5.1f R%+5.1f",
            g_yaw, g_pitch, g_roll);
        LCD_ShowString(0, y, g_buf,
            mpu6050_ready ? UI_TEXT : UI_RED, UI_BG);

        /* Z 轴角速率 + 温度 */
        y = 68;
        extern short gyro[3];
        /* 陀螺仪原始数据 (LSB) → 近似 dps: LSB/16.4 (@2000dps量程) */
        float gz_dps = (float)gyro[2] / 16.4f;
        snprintf(g_buf, 32, "GZ:%+6.2f dps       ", gz_dps);
        LCD_ShowString(0, y, g_buf, UI_TEXT_DIM, UI_BG);

        /* 灰度传感器可视化 */
        y = 78;
        extern uint16_t g_gs_values[8];
        extern int16_t g_gs_position;
        extern uint8_t g_gs_line_detected;
        extern uint8_t g_gs_line_count;
        char gs_buf[9];
        uint8_t i;
        for (i = 0; i < 8; i++) {
            gs_buf[i] = (g_gs_values[i] == 0) ? '#' : '_';
        }
        gs_buf[8] = '\0';
        snprintf(g_buf, 32, "Gray %s Pos:%+4d", gs_buf, (int)g_gs_position);
        LCD_ShowString(0, y, g_buf, UI_TEXT, UI_BG);

        /* 线检测状态 */
        y = 88;
        snprintf(g_buf, 32, "GS %s Line:%dch     ",
            g_gs_line_detected ? "OK " : "OFF",
            (int)g_gs_line_count);
        LCD_ShowString(0, y, g_buf,
            g_gs_line_detected ? UI_GREEN : UI_RED, UI_BG);

        /* MPU + 按键状态 */
        y = 98;
        snprintf(g_buf, 32, "MPU:%-3s Key:%-2d M:%-2d",
            mpu6050_ready ? "OK" : "OFF",
            (int)g_last_key_event,
            (int)g_current_mode);
        LCD_ShowString(0, y, g_buf, UI_TEXT, UI_BG);

        /* 运行状态 */
        y = 108;
        snprintf(g_buf, 32, "Run:%-1d Emg:%-1d         ",
            (int)ModeMgr_IsRunning(),
            (int)g_emergency_stop);
        LCD_ShowString(0, y, g_buf,
            g_emergency_stop ? UI_RED : UI_TEXT, UI_BG);

        /* 累计里程 */
        y = 118;
        float total_m = (float)(g_cumul_left + g_cumul_right) * 0.5f
                      * ROBOT_MM_PER_PULSE / 1000.0f;
        snprintf(g_buf, 32, "Tot %6.2f m           ", total_m);
        LCD_ShowString(0, y, g_buf, UI_TEXT_DIM, UI_BG);

        /* 左右轮脉冲比 — 诊断硬件动力不平衡 */
        y = 128;
        float ratio = (g_cumul_right > 100)
            ? (float)g_cumul_left / (float)g_cumul_right : 1.0f;
        snprintf(g_buf, 32, "LRat %.3f              ", ratio);
        uint16_t rat_color = (ratio > 1.02f || ratio < 0.98f)
            ? UI_RED : UI_TEXT_DIM;
        LCD_ShowString(0, y, g_buf, rat_color, UI_BG);
    }
}

static uint8_t is_done(void)
{
    return 0;  /* M0 永不自动完成 */
}

static void stop(void)
{
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
}

const ModeInterface mode_idle = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M0:IDLE",
};
