/**
 * @file    grayscale.c
 * @brief   八路灰度传感器驱动实现
 */

#include "grayscale.h"
#include "delay.h"

/* ---- 内部函数: 选择通道 (3-bit MUX) ---- */
static void _SelectChannel(uint8_t channel)
{
    GS_AD0_WRITE((channel >> 0) & 0x01);
    GS_AD1_WRITE((channel >> 1) & 0x01);
    GS_AD2_WRITE((channel >> 2) & 0x01);
}

/* ---- 内部函数: 读取 OUT 引脚并取反 ---- */
static uint16_t _ReadOUT(void)
{
    /* 传感器输出取反: OUT=LOW(白)=0 → 返回 1(白)
     *                  OUT=HIGH(黑)=1 → 返回 0(黑) */
    return !GS_OUT_READ();
}

/* ---- 线位置加权表: 8 通道对称权值 ---- */
static const int8_t gPositionWeights[GRAYSCALE_CHANNELS] = {
    -6, -4, -2, -1,    /* 左 4 通道 */
    +1, +2, +4, +6     /* 右 4 通道 */
};

/* ---- 滤波窗口 ---- */
static int16_t gFilterBuf[GRAYSCALE_FILTER_WINDOW];
static uint8_t gFilterIdx = 0;
static uint8_t gFilterFull = 0;
static int16_t gLastPosition = 0;  /* 上次有效值 */

/* ============================================================================
 *  API 实现
 * ============================================================================ */

/**
 * @brief  初始化灰度传感器
 * @note   GPIO 配置已在 ti_msp_dl_config.c 的 SYSCFG_DL_GPIO_init() 中完成
 *         此处仅初始化软件状态
 */
void Grayscale_Init(void)
{
    uint8_t i;
    for (i = 0; i < GRAYSCALE_FILTER_WINDOW; i++) {
        gFilterBuf[i] = 0;
    }
    gFilterIdx  = 0;
    gFilterFull = 0;
    gLastPosition = 0;
}

/**
 * @brief  读取全部 8 通道原始值
 */
void Grayscale_ReadAll(uint16_t *values)
{
    uint8_t i;
    for (i = 0; i < GRAYSCALE_CHANNELS; i++) {
        _SelectChannel(i);
        delay_us(GRAYSCALE_SETTLE_US);
        values[i] = _ReadOUT();
    }
}

/**
 * @brief  读取单个通道值
 */
uint16_t Grayscale_ReadChannel(uint8_t channel)
{
    if (channel >= GRAYSCALE_CHANNELS) {
        return 0;
    }
    _SelectChannel(channel);
    delay_us(GRAYSCALE_SETTLE_US);
    return _ReadOUT();
}

/**
 * @brief  计算线位置 (差比和差算法)
 *
 * 改进: 加权平均的致命问题是边缘发散 — 只有1个传感器看到线时,
 *       分母=1, 输出直接跳到±80, 且丢线时分母=0会崩。
 *
 * 差比和差: position = Σ(weight × is_black) / (count_black + DAMPING) × SCALE
 *   DAMPING=2: 丢线时 0/2=0 自然归中, 边缘单通道时 ±8/(1+2)×20≈±53 不再跳变
 *   SCALE=20:  补偿阻尼带来的数值缩小, 保持输出 ~±50 便于 PID 参数复用
 *
 * @param  values  8 通道原始值 (0=黑/线, 1=白/背景)
 * @return 线位置偏差: ~-53(极左) ~ 0(正中) ~ +53(极右)
 */
int16_t Grayscale_CalcPosition(const uint16_t *values)
{
    int32_t sum_weight = 0;
    uint8_t count_black = 0;
    uint8_t i;

    for (i = 0; i < GRAYSCALE_CHANNELS; i++) {
        if (values[i] == 0) {  /* 黑 = 线 */
            sum_weight += gPositionWeights[i];
            count_black++;
        }
    }

    /* 差比和差: 分母加阻尼, 杜绝除零和边缘跳变 */
    int16_t position = (int16_t)((sum_weight * GRAYSCALE_SCALE)
                     / (int32_t)(count_black + GRAYSCALE_DAMPING));

    if (count_black > 0) {
        gLastPosition = position;
    }
    /* 丢线时返回0, line_detected=0 让转向PID维持上次输出 */

    return position;
}

/**
 * @brief  更新灰度传感器数据 (读 + 算 + 滤波)
 *
 * 滑动窗口平均滤波:
 *   filtered = (buf[0] + buf[1] + ... + buf[N-1]) / N
 */
void Grayscale_Update(GrayscaleData *data)
{
    uint8_t i;
    int32_t filter_sum = 0;

    /* 步骤1: 读取 8 通道原始值 */
    Grayscale_ReadAll(data->channel_values);

    /* 步骤2: 计算线位置 */
    data->raw_position = Grayscale_CalcPosition(data->channel_values);

    /* 步骤3: 检测线状态 */
    data->line_count = 0;
    for (i = 0; i < GRAYSCALE_CHANNELS; i++) {
        if (data->channel_values[i] == 0) {
            data->line_count++;
        }
    }
    data->line_detected = (data->line_count > 0) ? 1 : 0;

    /* 步骤4: 滑动窗口平均滤波 */
    gFilterBuf[gFilterIdx] = data->raw_position;
    gFilterIdx++;
    if (gFilterIdx >= GRAYSCALE_FILTER_WINDOW) {
        gFilterIdx = 0;
        gFilterFull = 1;
    }

    uint8_t filter_count = gFilterFull ? GRAYSCALE_FILTER_WINDOW : gFilterIdx;
    if (filter_count == 0) filter_count = 1;  /* 首次调用 */

    for (i = 0; i < filter_count; i++) {
        filter_sum += gFilterBuf[i];
    }
    data->filtered_position = (int16_t)(filter_sum / filter_count);
}

/**
 * @brief  获取 8 通道可视化字符串
 */
void Grayscale_Visualize(const uint16_t *values, char *buf)
{
    uint8_t i;
    for (i = 0; i < GRAYSCALE_CHANNELS; i++) {
        /* ■ = 0xDB (扩展ASCII黑方块), □ = 0xA1 (扩展ASCII白方块)
         * 使用 ASCII 兼容字符: # = 线(黑), _ = 背景(白) */
        buf[i] = (values[i] == 0) ? '#' : '_';
    }
    buf[GRAYSCALE_CHANNELS] = '\0';
}
