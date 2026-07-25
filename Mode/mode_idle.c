/**
 * @file    mode_idle.c
 * @brief   M0: 待机调试 — 简洁 LCD 显示 (128×160, 8×16字体, 10行)
 *
 * 布局 — 每行一个主题, 标签在前、数值在后, 颜色区分状态:
 *   Row 0: [标题栏] 蓝底白字
 *   Row 1: 状态行   绿色OK / 红色ERR
 *   Row 2: 左编码器  累计脉冲 + 方向位
 *   Row 3: 右编码器  累计脉冲 + 方向位
 *   Row 4: 行驶距离  单位米
 *   Row 5: 偏航+俯仰 单位度
 *   Row 6: MPU状态   OK=绿 / OFF=红
 *   Row 7: 电机PWM   L/R
 *   Row 8: 陀螺Z轴  角速率 dps (漂移诊断)
 *   Row 9: 按键+模式
 *
 * 刷新率: 5Hz (200ms)
 */

#include "mode_common.h"
#include "mode_manager.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/mpu6050.h"
#include "../BSP/motor.h"
#include "../BSP/encoder.h"

/* ---- 显示缓冲 ---- */
static char g_buf[32];
extern uint8_t g_last_key_event;

/* ---- 累计脉冲 (不清零) ---- */
static int32_t g_cumul_left  = 0;
static int32_t g_cumul_right = 0;

/* ---- 颜色 ---- */
#define C_TITLE_BG   BLUE
#define C_TITLE_FG   WHITE
#define C_OK         GREEN
#define C_WARN       YELLOW
#define C_ERR        RED
#define C_LAB        BLUE
#define C_VAL        BLACK
#define C_DIM        GRAY
#define C_BG         WHITE

/* ---- 辅助: 右对齐填空白 ---- */
static void _PadRight(char *buf, int len)
{
    int i;
    for (i = 0; i < len && buf[i]; i++);
    while (i < len) buf[i++] = ' ';
    buf[len] = '\0';
}

static void _DrawTitle(void)
{
    LCD_Fill(0, 0, LCD_WIDTH, 16, C_TITLE_BG);
    LCD_ShowString(0, 0, "  SMART CAR    ", C_TITLE_FG, C_TITLE_BG);
}

static void _DrawStatus(void)
{
    const char *st;
    uint16_t    clr;
    if (g_emergency_stop)      { st = "E-STOP!"; clr = C_ERR;  }
    else if (ModeMgr_IsRunning()) { st = "RUN ";  clr = C_OK;   }
    else                       { st = "STOP";  clr = C_VAL; }

    snprintf(g_buf, 32, "M0:IDLE     %s ", st);
    _PadRight(g_buf, 16);
    LCD_ShowString(0, 16, g_buf, clr, C_BG);
}

static void _DrawEncL(void)
{
    snprintf(g_buf, 32, "EncL %+6d     ", (int)g_cumul_left);
    _PadRight(g_buf, 16);
    LCD_ShowString(0, 32, g_buf, C_VAL, C_BG);
}

static void _DrawEncR(void)
{
    snprintf(g_buf, 32, "EncR %+6d     ", (int)g_cumul_right);
    _PadRight(g_buf, 16);
    LCD_ShowString(0, 48, g_buf, C_VAL, C_BG);
}

static void _DrawDist(void)
{
    float dist_m = (float)(g_cumul_left + g_cumul_right) * 0.5f
                   * ENCODER_MM_PER_PULSE / 1000.0f;
    snprintf(g_buf, 32, "Dist %7.2f m", dist_m);
    _PadRight(g_buf, 16);
    LCD_ShowString(0, 64, g_buf, C_VAL, C_BG);
}

static void _DrawYawPitch(void)
{
    if (mpu6050_ready) {
        snprintf(g_buf, 32, "Yaw %+4.0f Pit %+3.0f", g_yaw, g_pitch);
    } else {
        snprintf(g_buf, 32, "Yaw  --- Pit  ---");
    }
    _PadRight(g_buf, 16);
    LCD_ShowString(0, 80, g_buf, mpu6050_ready ? C_VAL : C_DIM, C_BG);
}

static void _DrawMpu(void)
{
    snprintf(g_buf, 32, "MPU %s           ",
        mpu6050_ready ? "OK " : "OFF");
    _PadRight(g_buf, 16);
    LCD_ShowString(0, 96, g_buf, mpu6050_ready ? C_OK : C_ERR, C_BG);
}

static void _DrawPwm(void)
{
    snprintf(g_buf, 32, "PWM L %3d R %3d ",
        (int)g_pwm_left, (int)g_pwm_right);
    _PadRight(g_buf, 16);
    LCD_ShowString(0, 112, g_buf,
        (g_pwm_left || g_pwm_right) ? C_VAL : C_DIM, C_BG);
}

static void _DrawGyroZ(void)
{
    extern short gyro[3];  /* mpu6050.c, DMP校准后角速度 */
    float gz_dps = (float)gyro[2] / 16.384f;  /* ±2000dps → LSB/16.384 */
    snprintf(g_buf, 32, "GZ %+6.1f dps   ", gz_dps);
    _PadRight(g_buf, 16);
    LCD_ShowString(0, 128, g_buf, mpu6050_ready ? C_VAL : C_DIM, C_BG);
}

static void _DrawKey(void)
{
    uint8_t raw = DL_GPIO_readPins(KEY_PORT, KEY_PIN) ? 0 : 1;
    uint8_t run = ModeMgr_IsRunning();
    snprintf(g_buf, 32, "KEY %s  M%d R%d  ",
        raw ? "*" : "-", (int)g_current_mode, (int)run);
    _PadRight(g_buf, 16);
    LCD_ShowString(0, 144, g_buf, raw ? C_OK : C_DIM, C_BG);
}

static void _DrawAll(void)
{
    _DrawTitle();
    _DrawStatus();
    _DrawEncL();
    _DrawEncR();
    _DrawDist();
    _DrawYawPitch();
    _DrawMpu();
    _DrawPwm();
    _DrawGyroZ();
    _DrawKey();
}

/* ===================================================================
 *  ModeInterface
 * =================================================================== */

static void init(void)
{
    Motor_Stop();
    g_cumul_left  = 0;
    g_cumul_right = 0;

    /* 确保 MPU6050 中断开启 (M1 退出时可能关闭了) */
    DL_GPIO_enableInterrupt(GPIOA, MPU6050_INT_PIN_PIN);

    LCD_Clear(C_BG);
    _DrawAll();
}

static uint8_t is_done(void) { return 0; }

static void stop(void) { Motor_Stop(); }

static void update(float dt)
{
    (void)dt;
    g_cumul_left  += g_enc_left_delta;
    g_cumul_right += g_enc_right_delta;

    static uint8_t tick = 0;
    if (++tick >= 20) {
        tick = 0;
        _DrawAll();
    }
}

const ModeInterface mode_idle = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M0:IDLE",
};
