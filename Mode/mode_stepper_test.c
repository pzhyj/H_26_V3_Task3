/**
 * @file    mode_stepper_test.c
 * @brief   M4 步进电机功能验证模式 — 安全低速测试
 *
 * 【测试目的】
 *   验证MS42CG+D36A步进电机驱动是否正常工作:
 *     1. EN使能/禁用 — 电机能否锁定/释放
 *     2. DIR方向控制 — 正反转是否正确
 *     3. STEP脉冲 — 速度控制是否平滑
 *     4. 编码器 — 脉冲计数是否正确
 *
 * 【安全措施】
 *   - 最大速度限制在 2000 step/s (很低, 肉眼可观察)
 *   - 所有运动都是往返闭环, 不会跑飞
 *   - 长按KEY随时切换到下一个测试项
 *   - 双击KEY紧急停止并释放电机
 *
 * 【测试项目 (短按KEY切换)】
 *   T0: 使能测试   — EN=0, 电机锁定, 手拧应有阻力
 *   T1: 正转测试   — 1000 step/s 正转, 持续运行
 *   T2: 反转测试   — 1000 step/s 反转
 *   T3: 变速测试   — 500→2000→500 step/s 来回扫频
 *   T4: 位置测试   — 往返 ±2000步, 梯形加减速
 *   T5: 编码器测试 — 手拧电机, 显示编码器脉冲数
 *
 * 【LCD布局】
 *   第0行: "M4:STEPPER TEST"
 *   第2行: "Test: XXXX"
 *   第3行: "Speed: +xxxxx sps"
 *   第4行: "Pos:   +xxxxx stp"
 *   第5行: "Enc:   +xxxxx pls"
 *   第7行: "Short:Next Test"
 *   第8行: "Long:Prev  Dbl:STOP"
 */

#include "mode_common.h"
#include "../BSP/stepper.h"
#include <stdio.h>

/* ============================================================================
 *  测试项枚举
 * ============================================================================ */

typedef enum {
    TEST_ENABLE    = 0,   /**< T0: 使能/锁定测试 */
    TEST_FWD       = 1,   /**< T1: 正转 @1000 sps */
    TEST_REV       = 2,   /**< T2: 反转 @1000 sps */
    TEST_SWEEP     = 3,   /**< T3: 变速扫频 */
    TEST_POS       = 4,   /**< T4: 往返位置测试 */
    TEST_ENCODER   = 5,   /**< T5: 编码器读数测试 */
    TEST_COUNT     = 6,
} TestItem;

/* ============================================================================
 *  模式私有数据
 * ============================================================================ */

static TestItem   g_test_item;
static uint8_t    g_test_done;
static int32_t    g_sweep_speed;       /* 扫频当前速度 */
static int8_t     g_sweep_dir;         /* 扫频方向 (1=加速, -1=减速) */
static uint32_t   g_sweep_timer;       /* 扫频计时 */
static int32_t    g_pos_target;        /* 位置测试目标 */
static uint8_t    g_pos_phase;         /* 位置测试阶段 */
static uint32_t   g_pos_timer;         /* 位置测试停留计时 */
static char       g_lcd_buf[32];
static int32_t    g_enc_last;          /* 编码器上次读数 */

/* ============================================================================
 *  安全LCD显示
 * ============================================================================ */

static void lcd_safe(uint8_t row, const char *str, uint16_t fg, uint16_t bg)
{
    uint8_t y = row * 16;
    if (y > 144) y = 144;
    LCD_ShowString(0, y, (char *)str, fg, bg);
}

/* ============================================================================
 *  获取测试项名称
 * ============================================================================ */

static const char *test_name(TestItem t)
{
    switch (t) {
    case TEST_ENABLE:   return "ENABLE LOCK   ";
    case TEST_FWD:      return "FWD @1000 sps ";
    case TEST_REV:      return "REV @1000 sps ";
    case TEST_SWEEP:    return "SPEED SWEEP   ";
    case TEST_POS:      return "POS MOVE +/-  ";
    case TEST_ENCODER:  return "ENCODER READ  ";
    default:            return "UNKNOWN       ";
    }
}

/* ============================================================================
 *  模式接口
 * ============================================================================ */

static void stepper_test_init(void)
{
    /* 确保步进电机处于安全状态 */
    Stepper_Stop();           /* 停脉冲 */
    Stepper_Enable();         /* EN拉低, 使能锁定 */

    g_test_item    = TEST_ENABLE;
    g_test_done    = 0;
    g_sweep_speed  = 500;
    g_sweep_dir    = 1;
    g_sweep_timer  = 0;
    g_pos_target   = 0;
    g_pos_phase    = 0;
    g_pos_timer    = 0;
    g_enc_last     = 0;

    LCD_Clear(WHITE);
    lcd_safe(0, "M4:STEPPER TEST ", BLUE, WHITE);
    lcd_safe(7, "S:Next L:Prev  ", GRAY, WHITE);
    lcd_safe(8, "Dbl:STOP & EXIT", GRAY, WHITE);
}

static void stepper_test_update(float dt)
{
    uint32_t now_ms = g_sys_time_ms;
    int32_t cur_pos;
    int32_t cur_enc;
    (void)dt;

    /* 默认: 停止步进电机 (每个测试项自己决定是否启动) */
    /* 不在这里调用Stepper_SetSpeed(0), 让各测试控制 */

    switch (g_test_item) {

    /* ---- T0: 使能测试 ---- */
    case TEST_ENABLE:
        Stepper_SetSpeed(0);  /* 停脉冲, 仅保持锁定 */
        lcd_safe(2, "EN=LOCKED (try)", RED, WHITE);
        lcd_safe(3, "turn by hand...", BLACK, WHITE);
        break;

    /* ---- T1: 正转测试 ---- */
    case TEST_FWD:
        Stepper_SetSpeed(1000);  /* 1000 step/s 正转 */
        break;

    /* ---- T2: 反转测试 ---- */
    case TEST_REV:
        Stepper_SetSpeed(-1000); /* 1000 step/s 反转 */
        break;

    /* ---- T3: 变速扫频 ---- */
    case TEST_SWEEP:
        /* 每100ms调整一次速度: 500→2000→500→2000... */
        if (now_ms - g_sweep_timer >= 100) {
            g_sweep_timer = now_ms;
            g_sweep_speed += g_sweep_dir * 100;
            if (g_sweep_speed >= 2000) {
                g_sweep_speed = 2000;
                g_sweep_dir = -1;
            } else if (g_sweep_speed <= 500) {
                g_sweep_speed = 500;
                g_sweep_dir = 1;
            }
            Stepper_SetSpeed(g_sweep_speed);
        }
        break;

    /* ---- T4: 位置测试 (往返 ±2000步) ---- */
    case TEST_POS:
        cur_pos = Stepper_GetPosition();
        switch (g_pos_phase) {
        case 0:  /* 去 +2000 */
            g_pos_target = 2000;
            Stepper_MoveTo(g_pos_target, 2000, 5000);
            g_pos_phase = 1;
            break;
        case 1:  /* 等待到位, 然后去 -2000 */
            if (Stepper_IsDone()) {
                if (now_ms - g_pos_timer > 500) {  /* 停半秒 */
                    g_pos_target = -2000;
                    Stepper_MoveTo(g_pos_target, 2000, 5000);
                    g_pos_phase = 2;
                    g_pos_timer = now_ms;
                }
            }
            break;
        case 2:  /* 等待到位, 然后回 0 */
            if (Stepper_IsDone()) {
                if (now_ms - g_pos_timer > 500) {
                    g_pos_target = 0;
                    Stepper_MoveTo(g_pos_target, 2000, 5000);
                    g_pos_phase = 3;
                    g_pos_timer = now_ms;
                }
            }
            break;
        case 3:  /* 回0完成, 重新开始 */
            if (Stepper_IsDone()) {
                if (now_ms - g_pos_timer > 500) {
                    g_pos_phase = 0;
                    g_pos_timer = now_ms;
                }
            }
            break;
        }
        break;

    /* ---- T5: 编码器测试 ---- */
    case TEST_ENCODER:
        Stepper_SetSpeed(0);  /* 电机释放, 手拧观察编码器 */
        lcd_safe(2, "Turn motor by  ", BLACK, WHITE);
        lcd_safe(3, "hand, watch enc", BLACK, WHITE);
        break;
    }

    /* ---- LCD 显示 (通用) ---- */
    cur_pos = Stepper_GetPosition();
    snprintf(g_lcd_buf, 32, "Test: %s", test_name(g_test_item));
    lcd_safe(2, g_lcd_buf, BLACK, WHITE);

    snprintf(g_lcd_buf, 32, "Speed:%+6d sps ", (int)Stepper_GetSpeed());
    lcd_safe(4, g_lcd_buf, BLACK, WHITE);

    snprintf(g_lcd_buf, 32, "Pos:  %+6d stp ", (int)cur_pos);
    lcd_safe(5, g_lcd_buf, BLACK, WHITE);

    /* 读取编码器脉冲 (g_stepper_enc_pulses 在main.c中定义) */
    extern volatile int32_t g_stepper_enc_pulses;
    cur_enc = g_stepper_enc_pulses;
    snprintf(g_lcd_buf, 32, "Enc:  %+6d pls ", (int)cur_enc);
    lcd_safe(6, g_lcd_buf, BLACK, WHITE);

    /* 编码器变化量 (调试用) */
    snprintf(g_lcd_buf, 32, "dEnc: %+5d     ", (int)(cur_enc - g_enc_last));
    lcd_safe(7, g_lcd_buf, GRAY, WHITE);
    g_enc_last = cur_enc;
}

static uint8_t stepper_test_is_done(void)
{
    return g_test_done;
}

static void stepper_test_stop(void)
{
    Stepper_Stop();
    Stepper_Disable();  /* 释放电机 */
    g_test_done = 0;
}

/* ============================================================================
 *  按键处理 (由外部调用, 或在这里通过ModeMgr处理)
 *  注意: 模式层不直接处理按键, 由ModeMgr统一分派。
 *  本模式的 test_item 切换通过 mode_common 机制实现。
 *  短按→切下一个测试项, 长按→切上一个, 双击→退出
 * ============================================================================ */

/**
 * @brief  切换到下一个测试项
 */
void StepperTest_NextItem(void)
{
    Stepper_Stop();
    Stepper_SetZero();  /* 归零位置 */
    g_pos_phase = 0;
    g_pos_timer = g_sys_time_ms;
    g_test_item = (g_test_item + 1) % TEST_COUNT;
}

/**
 * @brief  切换到上一个测试项
 */
void StepperTest_PrevItem(void)
{
    Stepper_Stop();
    Stepper_SetZero();
    g_pos_phase = 0;
    g_pos_timer = g_sys_time_ms;
    if (g_test_item == 0) {
        g_test_item = TEST_COUNT - 1;
    } else {
        g_test_item = (TestItem)(g_test_item - 1);
    }
}

/* ============================================================================
 *  模式接口导出
 * ============================================================================ */

const ModeInterface mode_stepper_test = {
    .init    = stepper_test_init,
    .update  = stepper_test_update,
    .is_done = stepper_test_is_done,
    .stop    = stepper_test_stop,
    .name    = "M4:STEP TEST",
};
