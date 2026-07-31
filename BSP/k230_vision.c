/**
 * @file    k230_vision.c
 * @brief   K230视觉模块驱动实现 — UART2 RX中断 + 环形缓冲区 + 帧解析
 *
 * 【接收流程】
 *   1. UART2 RX中断触发 → 读取1字节 → 存入环形缓冲区
 *   2. 主循环每10ms调用 K230_Poll() → 扫描缓冲区找'\n'
 *   3. 提取完整帧 → strncpy到临时buffer → 解析球位置坐标
 *   4. 更新全局 g_k230_ball 结构体
 *
 * 【UART2配置】
 *   波特率: 921600 (I_BRD=2, F_BRD=46 @40MHz UART时钟)
 *   数据位: 8, 停止位: 1, 无校验
 *   FIFO: 使能, RX阈值=1字节
 *   中断: RX FIFO阈值中断
 */

#include "k230_vision.h"
#include <string.h>   /* memmove, strncmp */
#include <stdbool.h>  /* bool */

/* ============================================================================
 *  环形缓冲区
 * ============================================================================ */

static struct {
    uint8_t  buf[K230_RX_BUF_SIZE];
    volatile uint16_t head;   /**< 写指针 (ISR写入) */
    uint16_t tail;            /**< 读指针 (主循环读取) */
    uint16_t overflow_cnt;    /**< 溢出计数 (调试用) */
} g_k230_rx;

/* ============================================================================
 *  全局球位置数据
 * ============================================================================ */

static K230_BallData g_k230_ball;

/* ============================================================================
 *  内部函数声明
 * ============================================================================ */

/** 环形缓冲区中可读字节数 */
static inline uint16_t ring_available(void)
{
    if (g_k230_rx.head >= g_k230_rx.tail) {
        return g_k230_rx.head - g_k230_rx.tail;
    } else {
        return K230_RX_BUF_SIZE - g_k230_rx.tail + g_k230_rx.head;
    }
}

/** 从环形缓冲区读1字节 (调用前需确保 available > 0) */
static inline uint8_t ring_read(void)
{
    uint8_t ch = g_k230_rx.buf[g_k230_rx.tail];
    g_k230_rx.tail = (g_k230_rx.tail + 1) % K230_RX_BUF_SIZE;
    return ch;
}

/** 在环形缓冲区中查找换行符, 返回偏移量, -1=未找到 */
static int16_t ring_find_newline(void)
{
    uint16_t avail = ring_available();
    uint16_t idx;
    for (idx = 0; idx < avail; idx++) {
        uint16_t pos = (g_k230_rx.tail + idx) % K230_RX_BUF_SIZE;
        if (g_k230_rx.buf[pos] == '\n') {
            return (int16_t)idx;
        }
    }
    return -1;
}

/**
 * @brief  手动字符串转浮点数 (替代sscanf, 适用于嵌入式环境)
 * @param  str  格式: "+12.5" 或 "-048.3" 或 "12.5"
 * @return 浮点值
 */
static float str_to_float(const char *str)
{
    float result = 0.0f;
    float fraction = 0.0f;
    float divisor = 1.0f;
    int8_t sign = 1;
    uint8_t in_fraction = 0;

    if (*str == '+') { str++; }
    else if (*str == '-') { sign = -1; str++; }

    while (*str) {
        if (*str == '.') {
            in_fraction = 1;
            str++;
            continue;
        }
        if (*str < '0' || *str > '9') break;

        if (in_fraction) {
            divisor *= 10.0f;
            fraction = fraction * 10.0f + (float)(*str - '0');
        } else {
            result = result * 10.0f + (float)(*str - '0');
        }
        str++;
    }
    return sign * (result + fraction / divisor);
}

/**
 * @brief  解析一帧数据, 提取球位置
 * @note   支持多种帧格式:
 *           "BALL:+12.5,+1.2"  — 完整格式
 *           "+12.5,+1.2"       — 简化格式
 *           "LOST"             — 球丢失
 *         逗号分隔X和Y坐标, 单位mm
 */
static void parse_frame(const char *frame, uint32_t current_ms)
{
    const char *p;
    char num_buf[16];
    uint8_t num_idx;
    float x_mm = 0.0f, y_mm = 0.0f;
    uint8_t field;

    /* 跳过帧头 "BALL:" (如果存在) */
    p = frame;
    if (p[0] == 'B' && p[1] == 'A' && p[2] == 'L'
        && p[3] == 'L' && p[4] == ':') {
        p += 5;
    }

    /* 检查 "LOST" */
    if (p[0] == 'L' && p[1] == 'O' && p[2] == 'S' && p[3] == 'T') {
        g_k230_ball.valid   = 0;
        g_k230_ball.timeout = 0;
        g_k230_ball.frame_count++;
        return;
    }

    /* 解析两个浮点数 (逗号分隔) */
    for (field = 0; field < 2; field++) {
        /* 跳过空白 */
        while (*p == ' ' || *p == '\r') p++;
        if (*p == '\0') break;

        /* 提取一个数字字符串 */
        num_idx = 0;
        while (*p && *p != ',' && *p != ' ' && *p != '\r'
               && num_idx < 15) {
            num_buf[num_idx++] = *p++;
        }
        num_buf[num_idx] = '\0';

        /* 转换为浮点数 */
        if (field == 0) {
            x_mm = str_to_float(num_buf);
        } else {
            y_mm = str_to_float(num_buf);
        }

        /* 跳过逗号 */
        if (*p == ',') p++;
    }

    /* 范围检查 */
    {
        float abs_x = (x_mm >= 0) ? x_mm : -x_mm;
        float abs_y = (y_mm >= 0) ? y_mm : -y_mm;

        if (abs_x <= (float)K230_BALL_POS_MAX_MM
            && abs_y <= (float)K230_BALL_POS_MAX_MM) {
            g_k230_ball.pos_x_mm       = x_mm;
            g_k230_ball.pos_y_mm       = y_mm;
            g_k230_ball.valid          = 1;
            g_k230_ball.timeout        = 0;
            g_k230_ball.last_update_ms = current_ms;
            g_k230_ball.frame_count++;
            return;
        }
    }
    g_k230_ball.error_count++;
}

/* ============================================================================
 *  UART2 RX中断服务程序
 * ============================================================================
 *
 * 每次RX FIFO达到阈值(≥1字节)触发:
 *   1. 读取1字节
 *   2. 存入环形缓冲区
 *   3. 如果缓冲区满, 丢弃最旧字节 (覆盖tail)
 */

void UART_2_INST_IRQHandler(void)
{
    uint8_t ch;
    uint16_t next_head;

    /* 检查RX中断标志 (RX FIFO非空 = 有数据) */
    while (!DL_UART_isRXFIFOEmpty(UART_2_INST)) {
        ch = (uint8_t)DL_UART_receiveData(UART_2_INST);

        /* 存入环形缓冲区 */
        next_head = (g_k230_rx.head + 1) % K230_RX_BUF_SIZE;
        if (next_head != g_k230_rx.tail) {
            /* 缓冲区未满: 正常写入 */
            g_k230_rx.buf[g_k230_rx.head] = ch;
            g_k230_rx.head = next_head;
        } else {
            /* 缓冲区满: 丢弃旧数据 (tail前进1) */
            g_k230_rx.tail = (g_k230_rx.tail + 1) % K230_RX_BUF_SIZE;
            g_k230_rx.buf[g_k230_rx.head] = ch;
            g_k230_rx.head = next_head;
            g_k230_rx.overflow_cnt++;
        }
    }
}

/* ============================================================================
 *  API 实现
 * ============================================================================ */

/**
 * @brief  K230视觉模块初始化
 */
void K230_Init(void)
{
    /* 清空环形缓冲区 */
    g_k230_rx.head         = 0;
    g_k230_rx.tail         = 0;
    g_k230_rx.overflow_cnt = 0;

    /* 初始化球位置数据 */
    g_k230_ball.pos_x_mm       = 0.0f;
    g_k230_ball.pos_y_mm       = 0.0f;
    g_k230_ball.valid          = 0;
    g_k230_ball.timeout        = 1;
    g_k230_ball.last_update_ms = 0;
    g_k230_ball.frame_count    = 0;
    g_k230_ball.error_count    = 0;

    /* UART2 RX中断使能 — FIFO阈值≥1字节时触发
     * 注意: UART2硬件已在 SYSCFG_DL_UART_2_init() 中初始化 */
    DL_UART_enableInterrupt(UART_2_INST,
        DL_UART_INTERRUPT_RX);
    NVIC_SetPriority(UART_2_INST_INT_IRQN, 4);  /* 较低优先级 */
    NVIC_EnableIRQ(UART_2_INST_INT_IRQN);
}

/**
 * @brief  轮询处理UART2接收数据 (每10ms调用)
 */
void K230_Poll(uint32_t current_ms)
{
    char frame_buf[K230_FRAME_MAX_LEN];
    int16_t newline_pos;
    uint16_t i;

    /* 检查超时 */
    if (g_k230_ball.valid) {
        uint32_t elapsed = current_ms - g_k230_ball.last_update_ms;
        if (elapsed > K230_FRAME_TIMEOUT_MS) {
            g_k230_ball.timeout = 1;
            g_k230_ball.valid   = 0;
        }
    }

    /* 处理环形缓冲区中的所有完整帧 */
    while (1) {
        newline_pos = ring_find_newline();
        if (newline_pos < 0) break;  /* 没有完整帧 */

        /* 帧太长: 丢弃到换行符 */
        if ((uint16_t)newline_pos >= K230_FRAME_MAX_LEN - 1) {
            for (i = 0; i <= (uint16_t)newline_pos; i++) {
                ring_read();  /* 丢弃 */
            }
            g_k230_ball.error_count++;
            continue;
        }

        /* 提取帧 (不含换行符) */
        for (i = 0; i < (uint16_t)newline_pos; i++) {
            frame_buf[i] = (char)ring_read();
        }
        frame_buf[newline_pos] = '\0';
        ring_read();  /* 丢弃换行符 */

        /* 解析帧 */
        parse_frame(frame_buf, current_ms);
    }
}

/**
 * @brief  获取最新球位置数据
 */
const K230_BallData* K230_GetBallData(void)
{
    return &g_k230_ball;
}

/**
 * @brief  获取球在摆杆上的X轴位置
 */
float K230_GetBallX(void)
{
    return g_k230_ball.pos_x_mm;
}

/**
 * @brief  球是否被检测到
 */
uint8_t K230_IsBallDetected(void)
{
    return g_k230_ball.valid && !g_k230_ball.timeout;
}

/**
 * @brief  发送命令到K230
 */
void K230_SendCommand(const char *cmd)
{
    while (*cmd) {
        DL_UART_transmitDataBlocking(UART_2_INST, (uint8_t)(*cmd));
        cmd++;
    }
}
