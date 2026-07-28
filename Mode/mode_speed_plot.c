/**
 * @file    mode_speed_plot.c
 * @brief   M10: 实时速度曲线 + UART PID 参数在线调优
 *
 * 【功能概述】
 *   上半屏 (Y=0~80): 实时速度曲线, 左轮青色点、右轮橙色点
 *                     X 轴自动滚动, Y 轴 0~100 cm/s
 *   下半屏 (Y=82~144): 当前 PID 参数 + 实时速度值 + UART 连接状态
 *
 * 【UART 通信协议】
 *   硬件: UART0 (PA10 TX / PA11 RX), 115200 8N1
 *         CH340E USB转串口 ←→ PC 上位机
 *         蓝牙模块 HC-05 可接 UART3 (PB12 RX / PB13 TX)
 *   帧格式: ASCII 文本, 以 \r\n 结尾
 *
 *   上行 (MCU→上位机) 每 100ms 发送:
 *     $SPD,左轮速度(cm/s),右轮速度(cm/s)\r\n
 *     例: $SPD,68.2,67.8\r\n
 *
 *   下行 (上位机→MCU):
 *     查询参数: $QRY\r\n  → MCU回复当前Kp/Ki/Kd
 *     修改Kp:   $PID,P,16.5\r\n  → MCU更新SEED_KP并回复$OK\r\n
 *     修改Ki:   $PID,I,1.2\r\n
 *     修改Kd:   $PID,D,0.5\r\n
 *     错误:     $ERR\r\n
 *
 * 【速度曲线绘制原理】
 *   ST7735S 128×160, 速度曲线占用 Y=18~80 区域 (62px 高)
 *   Y 轴映射: 0 cm/s → Y=80, 100 cm/s → Y=18 (自底向上)
 *   X 轴: 每个采样点占 1px 宽, 128 个点历史数据, 满屏后左移
 *
 * 【旋转编码器预留】
 *   PB0 = A相 (中断计数), PB1 = B相 (方向检测)
 *   配合 PB21 按键确认参数选择
 *   当前版本预留硬件接口, 暂用 UART 调参
 */

#include "mode_common.h"
#include "../Control/speed_controller.h"
#include "../Control/robot_params.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"
#include "../BSP/lcd_ui.h"
#include "../BSP/mpu6050.h"
#include <math.h>
#include <string.h>

/* ============================================================================
 *  M10 模式参数
 * ============================================================================ */

/** 速度曲线巡行速度 (cm/s) — M10 让小车直行, 采集速度数据画曲线 */
#define PLOT_SPEED_CM_S       30.0f

/** 速度曲线 Y 轴范围 (cm/s) — LCD 62px 高度映射到此速度范围 */
#define PLOT_Y_MAX_CM_S       100.0f

/** 绘图区 — Y 起始 (标题栏下方) */
#define PLOT_AREA_Y1          18
/** 绘图区 — Y 结束 */
#define PLOT_AREA_Y2          80
/** 绘图区高度 (px) */
#define PLOT_AREA_H           (PLOT_AREA_Y2 - PLOT_AREA_Y1)

/** 速度曲线历史长度 (像素) — 最多存储 128 个采样点 */
#define PLOT_HISTORY_LEN       128

/** UART 接收缓冲区大小 */
#define UART_RX_BUF_SIZE       64

/** M10 超时 (秒) — 0=不超时, 持续运行 */
#define PLOT_TIMEOUT_S         0

/* ============================================================================
 *  静态变量
 * ============================================================================ */

static DualSpeedController g_sc;
static float    g_elapsed_s;

/* 速度曲线历史数据 */
static float    g_hist_left[PLOT_HISTORY_LEN];   /* 左轮速度历史 */
static float    g_hist_right[PLOT_HISTORY_LEN];  /* 右轮速度历史 */
static uint16_t g_hist_idx;                       /* 当前写入位置 */
static uint16_t g_hist_count;                     /* 已收集的样本数 */

/* UART 接收 */
static char     g_uart_rx_buf[UART_RX_BUF_SIZE];
static uint8_t  g_uart_rx_idx;
static uint8_t  g_uart_cmd_ready;  /* 1=收到完整命令, 待处理 */

/* 当前 PID 参数 (可在线修改) */
static float    g_tune_kp;
static float    g_tune_ki;
static float    g_tune_kd;

/* ============================================================================
 *  内部函数: 速度曲线绘制
 * ============================================================================ */

/**
 * @brief  清除绘图区 (Y=18~80) — 填充页面背景色
 */
static void _PlotClear(void)
{
    LCD_Fill(0, PLOT_AREA_Y1, LCD_WIDTH, PLOT_AREA_H, UI_BG);
}

/**
 * @brief  在速度曲线图上绘制一个采样点
 * @param  speed  速度值 (cm/s)
 * @param  color  像素颜色
 * @param  x_pos  X 位置 (0~127)
 *
 * Y 轴映射: speed=0 → y=PLOT_AREA_Y2(底部), speed=PLOT_Y_MAX → y=PLOT_AREA_Y1(顶部)
 * 超出范围的速度值钳位到边界
 */
static void _PlotPoint(float speed, uint16_t color, uint16_t x_pos)
{
    if (x_pos >= LCD_WIDTH) return;

    /* 速度→Y坐标映射: y = PLOT_AREA_Y2 - (speed/PLOT_Y_MAX) * PLOT_AREA_H */
    float ratio = speed / PLOT_Y_MAX_CM_S;
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;

    uint16_t y = (uint16_t)((float)PLOT_AREA_Y2 - ratio * (float)PLOT_AREA_H);
    if (y < PLOT_AREA_Y1) y = PLOT_AREA_Y1;
    if (y > PLOT_AREA_Y2) y = PLOT_AREA_Y2;

    /* 画一个 2×2 像素的小方块表示数据点 */
    LCD_DrawPixel(x_pos, y, color);
    if (x_pos + 1 < LCD_WIDTH) {
        LCD_DrawPixel(x_pos + 1, y, color);
        if (y + 1 < PLOT_AREA_Y2) {
            LCD_DrawPixel(x_pos, y + 1, color);
            LCD_DrawPixel(x_pos + 1, y + 1, color);
        }
    }
}

/**
 * @brief  重绘全部速度曲线 (全屏刷新时使用)
 *
 * 左轮曲线用青色, 右轮曲线用橙色
 * 当历史数据超过 128 个点时, 只显示最近 128 个
 */
static void _PlotRedrawAll(void)
{
    _PlotClear();

    /* Y 轴标尺线 — 每隔 20 cm/s 画一条水平参考线 */
    uint16_t y;
    for (y = PLOT_AREA_Y1; y <= PLOT_AREA_Y2; y += (PLOT_AREA_H / 5)) {
        /* 浅色虚线 — 用间隔像素模拟 */
        uint16_t x;
        for (x = 0; x < LCD_WIDTH; x += 4) {
            LCD_DrawPixel(x, y, UI_DIVIDER);
        }
    }

    /* 绘制速度数据 */
    uint16_t start = 0;
    uint16_t count = g_hist_count;
    if (count > PLOT_HISTORY_LEN) {
        start = g_hist_idx;  /* 循环缓冲区的起始位置 */
        count = PLOT_HISTORY_LEN;
    }

    uint16_t i;
    for (i = 0; i < count && i < LCD_WIDTH; i++) {
        uint16_t idx = (start + i) % PLOT_HISTORY_LEN;
        _PlotPoint(g_hist_left[idx], UI_ACCENT, i);     /* 青色=左轮 */
        _PlotPoint(g_hist_right[idx], UI_ORANGE, i + 1); /* 橙色=右轮 (错开1px防重叠) */
    }
}

/* ============================================================================
 *  内部函数: UART 通信
 * ============================================================================ */

/**
 * @brief  发送一行 UART 数据 (自动追加 \r\n)
 *
 * 使用 DL_UART_Main_transmitDataBlocking() 阻塞发送,
 * 因为 M10 模式下数据量小 (每 100ms 一行), 阻塞不影响实时性。
 */
static void _UART_SendLine(const char *str)
{
    /* UART0 发送 — 使用 driverlib API
     * DL_UART_Main_transmitData() 是非阻塞版本, 需要检查 FIFO
     * 这里用最简单的逐字节发送 */
    while (*str) {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)*str);
        str++;
    }
    DL_UART_Main_transmitDataBlocking(UART_0_INST, '\r');
    DL_UART_Main_transmitDataBlocking(UART_0_INST, '\n');
}

/**
 * @brief  处理收到的 UART 命令
 *
 * 命令格式: $PID,{P|I|D},{value}\r\n  或  $QRY\r\n
 * 在 UART0 中断中逐字节接收, 主循环中处理完整命令
 */
static void _UART_ProcessCmd(void)
{
    char cmd[8] = {0};
    char param;
    float value;
    char response[32];

    /* 解析: $PID,P,16.5 或 $QRY */
    if (strncmp(g_uart_rx_buf, "$QRY", 4) == 0) {
        /* 查询当前参数 */
        snprintf(response, 32, "$PARAM,Kp=%.1f,Ki=%.1f,Kd=%.1f",
            g_tune_kp, g_tune_ki, g_tune_kd);
        _UART_SendLine(response);
    }
    else if (sscanf(g_uart_rx_buf, "$PID,%c,%f", &param, &value) == 2) {
        switch (param) {
            case 'P':
            case 'p':
                g_tune_kp = value;
                /* 更新左右轮 PID 参数 */
                PID_SetTunings(&g_sc.left.pid, g_tune_kp, g_tune_ki, g_tune_kd);
                PID_SetTunings(&g_sc.right.pid, g_tune_kp, g_tune_ki, g_tune_kd);
                _UART_SendLine("$OK");
                break;
            case 'I':
            case 'i':
                g_tune_ki = value;
                PID_SetTunings(&g_sc.left.pid, g_tune_kp, g_tune_ki, g_tune_kd);
                PID_SetTunings(&g_sc.right.pid, g_tune_kp, g_tune_ki, g_tune_kd);
                _UART_SendLine("$OK");
                break;
            case 'D':
            case 'd':
                g_tune_kd = value;
                PID_SetTunings(&g_sc.left.pid, g_tune_kp, g_tune_ki, g_tune_kd);
                PID_SetTunings(&g_sc.right.pid, g_tune_kp, g_tune_ki, g_tune_kd);
                _UART_SendLine("$OK");
                break;
            default:
                _UART_SendLine("$ERR:UNKNOWN_PARAM");
                break;
        }
    } else {
        _UART_SendLine("$ERR:PARSE");
    }

    /* 清除接收缓冲 */
    g_uart_rx_idx = 0;
    g_uart_rx_buf[0] = '\0';
    g_uart_cmd_ready = 0;
}

/* ============================================================================
 *  模式接口实现
 * ============================================================================ */

static void init(void)
{
    int16_t base_pwm = (int16_t)(ROBOT_PWM_OFFSET
        + ROBOT_PWM_SLOPE * PLOT_SPEED_CM_S);
    Speed_Init(&g_sc, base_pwm);
    Speed_SetTarget(&g_sc, PLOT_SPEED_CM_S);
    Speed_ResetDistance(&g_sc);

    g_elapsed_s  = 0.0f;
    g_hist_idx   = 0;
    g_hist_count = 0;
    g_uart_rx_idx = 0;
    g_uart_cmd_ready = 0;

    /* 初始 PID 参数 = 当前系统默认值 */
    g_tune_kp = SPEED_KP;
    g_tune_ki = SPEED_KI;
    g_tune_kd = SPEED_KD;

    /* 清除历史数据 */
    uint16_t i;
    for (i = 0; i < PLOT_HISTORY_LEN; i++) {
        g_hist_left[i]  = 0.0f;
        g_hist_right[i] = 0.0f;
    }

    UI_ClearScreen();
    UI_DrawHeader("M10 SPEED PLOT", 0);
    UI_DrawStatusBar("[●]START  [↻]UART");
}

static void update(float dt)
{
    char buf[32];
    g_elapsed_s += dt;

    /* ---- 1. 编码器更新 ---- */
    Speed_UpdateEncoders(&g_sc, g_enc_left_delta, g_enc_right_delta, 1, 1);

    /* ---- 2. 速度 PID ---- */
    int16_t pwm_a, pwm_b;
    Speed_ControlUpdate(&g_sc, dt, &pwm_a, &pwm_b);

    /* 驱动电机 */
    if (!g_emergency_stop) {
        Motor_Set_Speed(pwm_a, pwm_b, MOTOR_DIR_FWD, MOTOR_DIR_FWD);
        g_pwm_left  = pwm_a;
        g_pwm_right = pwm_b;
    }

    /* ---- 3. 记录速度数据 (每个周期) ---- */
    float vL = (float)Speed_GetLeftSpeed_x10(&g_sc) / 10.0f;
    float vR = (float)Speed_GetRightSpeed_x10(&g_sc) / 10.0f;

    g_hist_left[g_hist_idx]  = vL;
    g_hist_right[g_hist_idx] = vR;
    g_hist_idx = (g_hist_idx + 1) % PLOT_HISTORY_LEN;
    if (g_hist_count < PLOT_HISTORY_LEN * 2) g_hist_count++;

    /* ---- 4. 处理 UART 命令 ---- */
    if (g_uart_cmd_ready) {
        _UART_ProcessCmd();
    }

    /* ---- 5. UART 上行发送 (每 10 个周期 = 100ms) ---- */
    static uint8_t uart_tick = 0;
    if (++uart_tick >= 10) {
        uart_tick = 0;
        snprintf(buf, 32, "$SPD,%.1f,%.1f", vL, vR);
        _UART_SendLine(buf);
    }

    /* ---- 6. LCD 刷新 (每 200ms) — 重绘曲线+数据 ---- */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;

        _PlotRedrawAll();

        /* 参数显示区 — Y=84~144 */
        /* Kp/Ki/Kd */
        snprintf(buf, 32, "Kp:%.1f Ki:%.1f Kd:%.1f",
            g_tune_kp, g_tune_ki, g_tune_kd);
        LCD_ShowString(0, 84, buf, UI_TEXT, UI_BG);

        /* 实时速度 */
        snprintf(buf, 32, "L:%5.1f R:%5.1f cm/s", vL, vR);
        LCD_ShowString(0, 96, buf, UI_ACCENT, UI_BG);

        /* PWM 输出 */
        snprintf(buf, 32, "PWM L:%4d R:%4d   ", (int)pwm_a, (int)pwm_b);
        LCD_ShowString(0, 108, buf, UI_TEXT_DIM, UI_BG);

        /* UART 状态 */
        snprintf(buf, 32, "UART:ACTIVE  %3ds  ",
            (int)g_elapsed_s);
        LCD_ShowString(0, 120, buf, UI_GREEN, UI_BG);

        /* 调参提示 */
        LCD_ShowString(0, 132, "$PID,P,{val} to tune", UI_TEXT_DIM, UI_BG);
    }
}

static uint8_t is_done(void)
{
    /* M10 不超时, 由按键退出 */
    if (PLOT_TIMEOUT_S > 0 && g_elapsed_s > PLOT_TIMEOUT_S) return 1;
    return 0;
}

static void stop(void)
{
    Speed_Stop(&g_sc);
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
    LCD_ShowString(0, 112, "PLOT STOPPED     ", UI_RED, UI_BG);
}

/* ============================================================================
 *  UART0 接收中断处理 (由 main.c / ISR 调用)
 * ============================================================================ */

/**
 * @brief  UART0 中断中调用的接收处理 — 将收到的字节存入环形缓冲
 * @param  byte  收到的字节
 *
 * 在 UART0_IRQHandler 中调用此函数。
 * 当收到 \n 时认为一条命令结束, 置 g_uart_cmd_ready 标志。
 *
 * ⚠️ 注意: UART0(RX=PA11) 和 I2C0(SDA=PA10/SCL=PA11) 共享引脚。
 *   不能同时使用 UART0 和 I2C0 MPU6050。
 *   使用 M10 时需确保 MPU6050 不被访问 (M10 不使用陀螺仪数据)。
 */
void M10_UART_RxHandler(uint8_t byte)
{
    if (byte == '\n' || byte == '\r') {
        if (g_uart_rx_idx > 0) {
            g_uart_rx_buf[g_uart_rx_idx] = '\0';
            g_uart_cmd_ready = 1;
            g_uart_rx_idx = 0;
        }
        return;
    }

    if (g_uart_rx_idx < UART_RX_BUF_SIZE - 1) {
        g_uart_rx_buf[g_uart_rx_idx++] = (char)byte;
    }
}

const ModeInterface mode_speed_plot = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M10:SPD PLOT",
};
