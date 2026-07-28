/**
 * @file    main.c
 * @brief   智能小车主程序 — 2026电赛智能车题目
 *
 * 【硬件平台】
 *   主控:   MSPM0G3507 (天猛星, 80MHz Cortex-M0+)
 *   电机:   MG310 × 2 (TB6612FNG 驱动, TIMA0 双路 PWM 10kHz)
 *   编码器: MG310 霍尔编码器 × 2 (GPIO 双边沿中断)
 *   灰度:   八路灰度传感器 (3-bit MUX, PA14-17)
 *   陀螺仪: MPU6050 (I2C0 400kHz + DMP @200Hz)
 *   LCD:    ST7735S 1.8" TFT (SPI1, 128×160)
 *   按键:   PB21 (短按=启停, 长按=切模式, 双击=急停)
 *
 * 【主循环频率】 100Hz (10ms)
 * 【LCD刷新频率】 5Hz (200ms)
 *
 * 【控制架构】
 *   三层级联 PID:
 *     外环: 位置/航向 (编码器/陀螺仪)
 *     中环: 转向 (灰度线位置)
 *     内环: 速度 (编码器)
 *
 * 【驾驶模式】
 *   M0: 待机调试 — 传感器 + 电机状态显示
 *   M1: 直线行驶 — 速度PID + 编码器航向纠正
 *   M2: 灰度巡线 — 灰度PID转向 + 陀螺仪航向PID (丢线切角度环)
 *   M3: 原地转弯 — 90°/180°/360° 往返测试
 *   M4: 正方形 — 100cm×4 边 ×3 圈
 *   M5: 角度记忆 — 锁 Yaw, 推歪自动回正
 *   M6: 位置记忆 — 锁原点, 推走自动回位
 *   M7: 圆弧行驶 — R=50cm, 3 圈, 每圈 LED 亮 3s
 *   M8: 前进后退 — 100cm 往返 ×3
 *   M9: PWM 标定 — 200→700, 线性回归算 OFFSET/SLOPE
 */

#include "ti_msp_dl_config.h"
#include "BSP/delay.h"
#include "BSP/motor.h"
#include "BSP/encoder.h"
#include "BSP/lcd_st7735s.h"
#include "BSP/grayscale.h"
#include "BSP/mpu6050.h"
#include "BSP/key.h"
#include "Mode/mode_manager.h"
#include "Mode/mode_common.h"

/* ============================================================================
 *  全局变量定义
 * ============================================================================ */

/* 系统运行时间 (由 SysTick ISR 更新) */
volatile uint32_t g_sys_time_ms = 0;

/* 编码器脉冲计数器 (由 GROUP1 ISR 更新, main 循环消费后清零) */
volatile int32_t g_enc_left_pulses  = 0;  /* Motor A / 左轮 */
volatile int32_t g_enc_right_pulses = 0;  /* Motor B / 右轮 */

/* 编码器增量 (由 main 循环每 10ms 快照, 模式层消费) */
volatile int32_t g_enc_left_delta  = 0;
volatile int32_t g_enc_right_delta = 0;

/* MPU6050 DMP 数据就绪标志 */
extern volatile uint8_t mpu6050_ready;

/* 灰度传感器数据缓存 */
uint16_t g_gs_values[8];
int16_t  g_gs_position;
uint8_t  g_gs_line_detected;
uint8_t  g_gs_line_count;
static GrayscaleData g_gs_data;

/* MPU6050 姿态角 */
float g_yaw   = 0.0f;
float g_pitch = 0.0f;
float g_roll  = 0.0f;

/* 电机 PWM (调试显示用) */
int16_t g_pwm_left  = 0;
int16_t g_pwm_right = 0;

/* 按键状态 */
static KeyState g_key_state;
uint8_t g_last_key_event = 0;   /* 最近一次按键事件 (调试用) */

/* M7 LED 覆盖标志: 非零时 main 循环跳过 LED 闪烁, 由 M7 控制 */
extern volatile uint8_t g_led_override;

/* 主循环计数器 (用于 LED/LCD 分频) */
static uint32_t g_loop_count = 0;

/* ============================================================================
 *  GROUP1 中断服务程序 — GPIOA 共享中断
 * ============================================================================
 *
 * 触发源 (共享 GROUP1 中断向量):
 *   PA27 = MPU6050 INT  (下降沿, DMP 数据就绪 @200Hz)
 *   PA25 = 编码器A A相  (双边沿, 左轮脉冲)
 *   PA26 = 编码器B A相  (双边沿, 右轮脉冲)
 *
 * 优先级: 高 — 编码器脉冲不可丢失
 */
void GROUP1_IRQHandler(void)
{
    uint32_t pending;

    /* ---- 读取所有已使能的中断挂起状态 ---- */
    pending = DL_GPIO_getEnabledInterruptStatus(GPIOA,
        MPU6050_INT_PIN_PIN | ENCODER_A_PIN | ENCODER_B_PIN);

    /* ---- 编码器优先 (快速路径): 必须在 Read_DMP 之前处理 ----
     * ⚠️ Read_DMP 通过 I2C 读取 DMP FIFO, 耗时较长。
     *   编码器双边沿中断频率可达数 kHz, 若等 MPU6050 处理完
     *   再清编码器标志, 中间的边沿事件会被 lost。
     *   因此编码器+1和清标志必须紧跟在 pending 读取之后,
     *   窗口尽量短, 减少丢脉冲。                          ---- */
    if (pending & ENCODER_A_PIN) {
        g_enc_left_pulses++;
        DL_GPIO_clearInterruptStatus(GPIOA, ENCODER_A_PIN);
    }

    if (pending & ENCODER_B_PIN) {
        g_enc_right_pulses++;
        DL_GPIO_clearInterruptStatus(GPIOA, ENCODER_B_PIN);
    }

    /* ---- PA27: MPU6050 DMP 数据就绪 (下降沿, 慢速路径) ---- */
    if (pending & MPU6050_INT_PIN_PIN) {
        if (mpu6050_ready) {
            Read_DMP();
            extern float Yaw, Pitch, Roll;
            g_yaw   = Yaw;
            g_pitch = Pitch;
            g_roll  = Roll;
        }
        DL_GPIO_clearInterruptStatus(GPIOA, MPU6050_INT_PIN_PIN);
    }
}

/* ============================================================================
 *  SysTick 中断 — 系统时钟基准
 * ============================================================================
 * SysTick 周期 = 80000 个 CPUCLK
 * @80MHz: 溢出时间 = 80000 / 80M = 1ms (1000Hz)
 * 每中断一次累加 1ms
 */
void SysTick_Handler(void)
{
    g_sys_time_ms += 1;
}

/* ============================================================================
 *  传感器数据采集 (每 10ms 调用)
 * ============================================================================ */

static void Sensor_Update(void)
{
    uint8_t i;

    /* 灰度传感器: 读通道 + 算位置 + 滤波 */
    Grayscale_Update(&g_gs_data);
    g_gs_position     = g_gs_data.filtered_position;
    g_gs_line_detected = g_gs_data.line_detected;
    g_gs_line_count    = g_gs_data.line_count;
    for (i = 0; i < 8; i++) {
        g_gs_values[i] = g_gs_data.channel_values[i];
    }

    /* MPU6050 数据在 GROUP1 ISR (Read_DMP) 中已更新
     * g_yaw/g_pitch/g_roll 直接可用 */
}

/* ============================================================================
 *  初始化
 * ============================================================================ */

static void System_Init(void)
{
    /* ---- 硬件初始化 (SysConfig 生成) ---- */
    SYSCFG_DL_init();

    /* 调试: PB22 低电平点亮 → clearPins = LED ON
     * ⚠️ 注意: 电气连接.md 记为"高电平点亮", 但实测代码使用低电平点亮。
     * 如果 LED 行为异常, 请用万用表确认硬件电路:
     *   - 若 PB22→R→LED阳极→GND: 高电平点亮 (电气连接.md描述)
     *   - 若 3V3→R→LED阳极→PB22: 低电平点亮 (当前代码假设) */
    DL_GPIO_clearPins(LEDB_PORT, LEDB_PIN_22_PIN);   /* LED ON = 步骤1通过 */

    /* ---- LCD 初始化 ---- */
    LCD_Init();
    DL_GPIO_setPins(LEDB_PORT, LEDB_PIN_22_PIN);     /* LED OFF = 步骤2通过 */
    DL_GPIO_enableOutput(LEDB_PORT, LEDB_PIN_22_PIN);
    LCD_Clear(BLACK);
    LCD_ShowString(0, 0, "SMART CAR V1.0", WHITE, BLACK);
    LCD_ShowString(0, 16, "Booting...", WHITE, BLACK);
    delay_ms(300);

    /* ---- 电机初始化 ---- */
    Motor_Init();
    DL_GPIO_clearPins(LEDB_PORT, LEDB_PIN_22_PIN);   /* LED ON = Motor done */
    LCD_ShowString(0, 32, "Motor: OK", GREEN, BLACK);
    delay_ms(100);

    /* ---- 编码器初始化 ---- */
    Encoder_Init();
    LCD_ShowString(0, 48, "Encoder: OK", GREEN, BLACK);
    delay_ms(100);

    /* ---- 灰度传感器初始化 ---- */
    Grayscale_Init();
    LCD_ShowString(0, 64, "Grayscale: OK", GREEN, BLACK);
    delay_ms(100);

    /* ---- MPU6050 初始化 (I2C0 PA10/PA11, INT PA27) ---- */
    MPU6050_initialize();
    DMP_Init();
    if (mpu6050_ready) {
        LCD_ShowString(0, 80, "MPU6050: OK", GREEN, BLACK);
    } else {
        LCD_ShowString(0, 80, "MPU6050: NO DMP", YELLOW, BLACK);
    }
    delay_ms(200);

    /* ---- 按键初始化 ---- */
    Key_Init(&g_key_state);
    LCD_ShowString(0, 96, "Key: OK", GREEN, BLACK);
    delay_ms(100);

    /* ---- 电机自检 ---- */
    LCD_ShowString(0, 112, "Motor SelfTest...", YELLOW, BLACK);
    Motor_SelfTest();
    LCD_ShowString(0, 112, "SelfTest: OK", GREEN, BLACK);
    delay_ms(300);

    /* ---- 双轮同步测试: 同PWM→看编码器比→判断哪边动力强 ---- */
    {
        int16_t balance_l = 0;
        Motor_BalanceTest(400, &balance_l);
    }

    /* ---- 模式管理器 ---- */
    ModeMgr_Init();

    /* ---- 启动画面 ---- */
    LCD_Clear(BLACK);
    LCD_ShowString(0, 32, " SMART CAR V1.0 ", WHITE, BLACK);
    LCD_ShowString(0, 56, " MSPM0G3507 80MHz", WHITE, BLACK);
    LCD_ShowString(0, 80, " 8 Mode | 3x PID ", WHITE, BLACK);
    LCD_ShowString(0, 112, " Press KEY start ", YELLOW, BLACK);
    delay_ms(1000);

    LCD_Clear(WHITE);

    /* ---- 使能 NVIC 中断 (编码器 + MPU6050 @ GROUP1) ---- */
    NVIC_EnableIRQ(GPIOA_INT_IRQn);

    /* ---- 使能全局中断 ---- */
    __enable_irq();
}

/* ============================================================================
 *  主循环
 * ============================================================================ */

int main(void)
{
    uint32_t last_tick_ms;
    const ModeInterface *mode_if;

    System_Init();

    last_tick_ms = g_sys_time_ms;

    /* ---- 主循环: 等待 SysTick 驱动 10ms 节拍 ---- */
    while (1) {
        uint32_t now_ms = g_sys_time_ms;

        /* 等待下一个 10ms 窗口 */
        if (now_ms < last_tick_ms + 10) {
            continue;
        }
        float dt = (float)(now_ms - last_tick_ms) / 1000.0f;
        last_tick_ms = now_ms;

        /* ---- 1. 传感器采集 ---- */
        Sensor_Update();

        /* ---- 2. 编码器脉冲消费 (原子快照 → 清零 → 存到 delta) ---- */
        __disable_irq();
        int32_t enc_left  = g_enc_left_pulses;
        int32_t enc_right = g_enc_right_pulses;
        g_enc_left_pulses  = 0;
        g_enc_right_pulses = 0;
        __enable_irq();

        g_enc_left_delta  = enc_left;
        g_enc_right_delta = enc_right;

        /* ---- 3. 按键扫描 ---- */
        KeyEvent key_ev = Key_Scan(&g_key_state, g_sys_time_ms);

        /* ---- 4. 按键事件处理 ---- */
        if (key_ev != KEY_EVENT_NONE) {
            g_last_key_event = (uint8_t)key_ev + 1;  /* +1 避开 0, 方便区分"无事件" */
            ModeMgr_HandleKey(key_ev);
        }

        /* ---- 5. 模式运行 ----
         * 始终调用 update() 以保持 LCD/传感器数据刷新,
         * 但仅在 g_running=1 时允许电机控制。
         * M0 待机模式通过 ModeMgr_IsRunning() 始终为 0 来禁止电机,
         * 但 update() 仍会在主循环中刷新传感器数据到 LCD。 */
        mode_if = Mode_GetInterface(g_current_mode);
        if (mode_if && !g_emergency_stop) {
            /* 对于非 M0 模式, 需要检查是否已启动 (短按启动后 g_running=1) */
            if (ModeMgr_IsRunning() || g_current_mode == MODE_IDLE) {
                mode_if->update(dt);
                if (mode_if->is_done()) {
                    mode_if->stop();
                    Motor_Stop();
                    /* 模式已完成 → 停止运行状态, 回到"显示信息"模式
                     * 用户需再次短按才能重新启动 */
                    ModeMgr_SetRunning(0);
                }
            }
        }

        /* ---- 6. LED 指示 ---- */
        g_loop_count++;
        if (g_led_override) {
            /* M7 等模式接管 LED 控制, 不做闪烁 */
        } else if (g_emergency_stop) {
            DL_GPIO_clearPins(LEDB_PORT, LEDB_PIN_22_PIN);   /* 常亮 */
        } else if (g_current_mode == MODE_IDLE) {
            /* 待机慢闪 1Hz */
            if (g_loop_count % 100 < 50)
                DL_GPIO_clearPins(LEDB_PORT, LEDB_PIN_22_PIN);
            else
                DL_GPIO_setPins(LEDB_PORT, LEDB_PIN_22_PIN);
        } else {
            /* 运行快闪 5Hz */
            if (g_loop_count % 20 < 10)
                DL_GPIO_clearPins(LEDB_PORT, LEDB_PIN_22_PIN);
            else
                DL_GPIO_setPins(LEDB_PORT, LEDB_PIN_22_PIN);
        }
    }
}
