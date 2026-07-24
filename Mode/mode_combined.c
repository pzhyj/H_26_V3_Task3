/**
 * @file    mode_combined.c
 * @brief   M8: 综合路考 — M1→M3→M2→M5 顺序执行, 模拟完整考试流程
 *
 * 流程:
 *   1. 直线行驶 200cm (M1)
 *   2. S弯曲线行驶 (M3)
 *   3. 直角转弯 (M2)
 *   4. 定点停车 (M5)
 *   5. 完成 → LCD 显示成绩
 */

#include "mode_common.h"
#include "../BSP/motor.h"
#include "../BSP/lcd_st7735s.h"

/* 子模式: 复用现有模式接口 */
extern const ModeInterface mode_straight;
extern const ModeInterface mode_s_curve;
extern const ModeInterface mode_right_angle;
extern const ModeInterface mode_precise_stop;

typedef enum {
    CB_PHASE_STRAIGHT = 0,
    CB_PHASE_S_CURVE,
    CB_PHASE_RIGHT_ANGLE,
    CB_PHASE_PRECISE_STOP,
    CB_PHASE_DONE,
    CB_PHASE_COUNT,
} CBPhase;

static const ModeInterface *g_sub_modes[CB_PHASE_COUNT] = {
    &mode_straight,
    &mode_s_curve,
    &mode_right_angle,
    &mode_precise_stop,
};

static const char *g_phase_names[CB_PHASE_COUNT] = {
    "STRAIGHT",
    "S-CURVE",
    "RIGHT-ANGLE",
    "PREC-STOP",
};

static CBPhase g_sub_phase;
static float g_elapsed_s;
static float g_total_score;  /* 总分 100 */

static void init(void)
{
    g_sub_phase = CB_PHASE_STRAIGHT;
    g_elapsed_s = 0.0f;
    g_total_score = 100.0f;

    /* 初始化子模式 */
    g_sub_modes[g_sub_phase]->init();

    LCD_Clear(WHITE);
    LCD_ShowString(0, 0, "M8:COMBINED  [▶]", BLACK, WHITE);
    LCD_ShowString(0, 16, "=== FULL TEST ===", BLACK, WHITE);
    LCD_ShowString(0, 112, "[SHORT]=STOP     ", BLACK, WHITE);
}

static void update(float dt)
{
    char buf[32];

    g_elapsed_s += dt;

    if (g_sub_phase >= CB_PHASE_DONE) return;

    /* 更新当前子模式 */
    g_sub_modes[g_sub_phase]->update(dt);

    /* 检查子模式是否完成 */
    if (g_sub_modes[g_sub_phase]->is_done()) {
        /* 停止当前子模式 */
        g_sub_modes[g_sub_phase]->stop();

        /* 切换到下一阶段 */
        g_sub_phase++;
        if (g_sub_phase >= CB_PHASE_DONE) {
            Motor_Stop();
            LCD_ShowString(0, 48, "ALL PHASES DONE! ", BLACK, WHITE);
            snprintf(buf, 32, "Score: %.0f/100   ", g_total_score);
            LCD_ShowString(0, 64, buf, BLACK, WHITE);
        } else {
            /* 初始化下一子模式 */
            g_sub_modes[g_sub_phase]->init();
        }
    }

    /* LCD 信息 */
    static uint8_t lcd_tick = 0;
    if (++lcd_tick >= 20) {
        lcd_tick = 0;
        if (g_sub_phase < CB_PHASE_DONE) {
            snprintf(buf, 32, "Phase %d/4: %s   ",
                g_sub_phase + 1, g_phase_names[g_sub_phase]);
            LCD_ShowString(0, 32, buf, BLACK, WHITE);
        }
        snprintf(buf, 32, "Time: %.1f s      ", g_elapsed_s);
        LCD_ShowString(0, 80, buf, BLACK, WHITE);
    }
}

static uint8_t is_done(void)
{
    return (g_sub_phase >= CB_PHASE_DONE) ? 1 : 0;
}

static void stop(void)
{
    if (g_sub_phase < CB_PHASE_DONE) {
        g_sub_modes[g_sub_phase]->stop();
    }
    Motor_Stop();
    g_pwm_left  = 0;
    g_pwm_right = 0;
}

const ModeInterface mode_combined = {
    .init    = init,
    .update  = update,
    .is_done = is_done,
    .stop    = stop,
    .name    = "M8:COMBINED",
};
