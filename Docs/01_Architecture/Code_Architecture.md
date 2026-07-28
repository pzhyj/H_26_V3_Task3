# 智能小车代码架构分析文档

> **项目**: 智能小车 (复现 2024 电赛 H 题, 备战 2026 省赛)
> **主控**: 嘉立创天猛星 MSPM0G3507 (ARM Cortex-M0+, 80MHz)
> **开发环境**: Keil MDK, TI SysConfig 1.21.1, MSPM0 SDK 2.02.00.05
> **文档版本**: v1.0
> **生成日期**: 2026-07-27

---

## 目录

1. [工程概览](#1-工程概览)
2. [树形文件结构图](#2-树形文件结构图)
3. [分层详细说明](#3-分层详细说明)
   - [3.1 应用层 (main.c + Mode/)](#31-应用层-mainc--mode)
   - [3.2 控制层 (Control/)](#32-控制层-control)
   - [3.3 算法库 (LIB/)](#33-算法库-lib)
   - [3.4 板级驱动 (BSP/)](#34-板级驱动-bsp)
   - [3.5 系统配置](#35-系统配置)
4. [参数速查表](#4-参数速查表)
5. [中断向量分配](#5-中断向量分配)
6. [数据流图](#6-数据流图)

---

## 1. 工程概览

### 1.1 项目简介

本项目为一辆基于 MSPM0G3507 的智能小车，实现以下功能：

- **M0 待机调试**: 所有传感器数据实时显示在 LCD 上，电机自检与平衡测试
- **M1 直线行驶**: 速度 PID 内环 + 编码器航向纠正外环，行驶指定距离
- **M2 灰度巡线**: 灰度转向 PID + 三状态机直角转弯，沿长方形轨迹行驶
- **M3 原地转弯测试**: 90度/180度/360度往返, 验证陀螺仪角度环精度
- **M4 正方形轨迹**: 100cm x 4边 x 3圈, 验证走直线+转90度组合精度
- **M5 角度记忆**: 锁定当前Yaw, 外力推歪后自动pivot回正, 持续监控60s
- **M6 位置记忆**: 锁原点(x,y,theta), 推走后几何导航(atan2)回位, 持续监控
- **M7 顺时针圆弧**: R=50cm, 3圈, 每圈完成PB22 LED亮3秒, ARC_RADIUS_CM可调
- **M8 前进后退**: +100cm→停1s→-100cm→停1s, 循环3次, 验证正反转距离控制
- **M9 PWM标定**: 固定PWM 200→700步进, 采稳态速度, 线性回归算OFFSET/SLOPE

### 1.2 硬件清单

| 模块       | 型号                | 接口                             |
| ---------- | ------------------- | -------------------------------- |
| 主控       | MSPM0G3507 (天猛星) | --                               |
| 左电机     | JGB37-520 编码电机   | TB6612FNG 驱动, TIMA0 PWM (PA8)  |
| 右电机     | JGB37-520 编码电机   | TB6612FNG 驱动, TIMA0 PWM (PA9)  |
| 左编码器   | JGB37-520 霍尔编码器 | A相=PA25 (双边沿中断), B相=PA31  |
| 右编码器   | JGB37-520 霍尔编码器 | A相=PA26 (双边沿中断), B相=PA28  |
| 陀螺仪     | MPU6050             | I2C0 (PA10/PA11), INT=PA27       |
| 灰度传感器 | 八路灰度            | 3-bit MUX (PA14-16) + OUT (PA17) |
| LCD        | ST7735S 1.8" TFT    | SPI1 (PB8/PB9), 128x160          |
| 按键       | 轻触开关            | PB21 (内部上拉)                  |

### 1.3 整体架构分层图

```
+=======================================================================+
|                           应用层 (APP)                                 |
|  main.c: 主循环调度 (100Hz / 10ms)                                    |
|  +------------------------------------------------------------------+ |
|  | Mode/ 目录: 驾驶模式 (每种模式实现 ModeInterface 四个虚函数)       | |
|  |   mode_common.c/h  — 公共接口 + 全局状态                          | |
|  |   mode_manager.c/h — 模式切换 + 按键映射                          | |
|  |   mode_idle.c      — M0 待机调试 (传感器+LCD)                     | |
|  |   mode_straight.c  — M1 直线行驶 (速度PID+编码器航向纠正)         | |
|  |   mode_line_track.c — M2 灰度巡线 (三状态机+直角转弯)             | |
|  |   mode_turn_test.c — M3 原地转弯测试 (陀螺仪角度环)               | |
|  |   mode_square.c    — M4 正方形轨迹 (直行+转90度组合)              | |
|  |   mode_angle_memory.c — M5 角度记忆 (锁定Yaw自动回正)             | |
|  |   mode_position_memory.c — M6 位置记忆 (odometry几何导航回位)     | |
|  |   mode_circle.c    — M7 顺时针圆弧 (差速圆弧)                     | |
|  |   mode_back_forth.c — M8 前进后退 (正反转距离对称)               | |
|  |   mode_pwm_calibrate.c — M9 PWM标定 (线性回归OFFSET/SLOPE)       | |
|  +------------------------------------------------------------------+ |
+=======================================================================+
                           | 调用
                           v
+=======================================================================+
|                          控制层 (Control)                              |
|  speed_controller.c/h  — 双轮独立速度 PID (内环)                      |
|  steer_controller.c/h  — 灰度线位置 → 差速转向 PID (外环)             |
|  heading_controller.c/h — MPU6050 航向锁定 PID (外环,备用)            |
+=======================================================================+
                           | 依赖
                           v
+=======================================================================+
|                          算法库 (LIB)                                  |
|  pid.c/h — 位置式 PID (积分分离 + Anti-Windup + 死区 + 输出限幅)      |
+=======================================================================+
                           | 依赖
                           v
+=======================================================================+
|                        板级驱动 (BSP)                                  |
|  motor.c/h       — TB6612FNG H 桥 PWM 调速 + 方向控制                 |
|  encoder.c/h     — JGB37-520 霍尔编码器脉冲计数 + 速度/距离转换          |
|  grayscale.c/h   — 八路灰度传感器 3-bit MUX 通道选择 + 位置加权       |
|  mpu6050.c/h     — I2C 通信 + DMP 姿态解算 (200Hz)                    |
|  key.c/h         — 按键消抖 + 短按/长按/双击/超长按检测               |
|  lcd_st7735s.c/h — ST7735S TFT SPI 驱动 + 8x16 ASCII 字库            |
|  delay.c/h       — SysTick 轮询精确微秒/毫秒延时                      |
|  i2c.c           — 软件模拟 I2C (用于 MPU6050 DMP 库)                 |
|  inv_mpu*.c/h    — InvenSense 官方 MPU6050 DMP 驱动库                 |
|  bsp_siic.h      — 软 I2C 接口抽象层                                  |
|  dmpKey.h        — DMP 固件密钥数据                                   |
|  dmpmap.h        — DMP 固件存储器映射                                  |
+=======================================================================+
                           | 依赖
                           v
+=======================================================================+
|                       系统配置 (System)                                |
|  empty.syscfg          — SysConfig 图形化引脚+外设+时钟配置入口        |
|  ti_msp_dl_config.c/h  — SysConfig 自动生成代码 (不可手改)            |
|  keil/                  — Keil 工程文件 (.uvprojx) + 链接脚本 (.sct)   |
+=======================================================================+
```

### 1.4 数据流向图

```
+---------+     +----------+     +-----------+
| MPU6050 |     | 编码器x2 |     | 灰度x8    |
| (DMP)   |     | (霍尔)   |     | (3-bit)  |
+----+----+     +----+-----+     +-----+-----+
     |               |                 |
     | INT @200Hz    | INT 双边沿      | 轮询 @100Hz
     v               v                 v
+--------------------------------------------------+
|             GROUP1 ISR (共享中断向量)              |
|  g_enc_left_pulses++ / g_enc_right_pulses++       |
|  Read_DMP() → g_yaw / g_pitch / g_roll            |
+--------------------------------------------------+
     |               |                 |
     | 原子快照+清零 |                 | Grayscale_Update()
     v               v                 v
+--------------------------------------------------+
|            主循环 (100Hz, 10ms节拍)                |
|  g_enc_left_delta / g_enc_right_delta             |
|  g_gs_position / g_gs_line_detected               |
|  g_yaw / g_pitch / g_roll (从 ISR 已更新)          |
+--------------------------------------------------+
     |
     | dt=0.01s
     v
+--------------------------------------------------+
|        Mode->update(dt) — 当前模式执行             |
|  M0: 累计脉冲, LCD 刷新                           |
|  M1: 速度PID + 编码器航向纠正 → 计算目标速度        |
|  M2: 灰度转向PID + 状态机(巡线/直行/旋转)          |
|  M3-M9: 各模式独立逻辑 (转弯/正方形/记忆/圆弧等)    |
+--------------------------------------------------+
     |
     | 目标速度 (cm/s) / 速度差 (mm/s)
     v
+--------------------------------------------------+
|     Control 层: 双轮速度 PID (SpeedController)     |
|  目标速度 vs 实测速度 → PID 计算 → PWM 修正量      |
|  BASE_PWM + pid_correction → PWM_A, PWM_B         |
+--------------------------------------------------+
     |
     | PWM (0-999, 4kHz)
     v
+--------------------------------------------------+
|  Motor_Set_Speed(pwm_a, pwm_b, FWD, FWD)          |
|  TIMA0 CCP → PA8/PA9 → TB6612FNG → JGB37-520 电机  |
+--------------------------------------------------+
```

---

## 2. 树形文件结构图

```
ModuleTest/                            [项目根目录]
|
|-- main.c                             [APP] 主程序: 初始化 + 100Hz 主循环
|-- empty.c                            [System] 空项目占位文件 (unused)
|-- empty.syscfg                       [System] SysConfig 图形配置入口
|-- ti_msp_dl_config.c                 [System] SysConfig 自动生成 (不可手改)
|-- ti_msp_dl_config.h                 [System] SysConfig 自动生成 (不可手改)
|
|-- Mode/                              [APP] 驾驶模式层
|   |-- mode_common.h                  [APP] 公共接口: ModeID 枚举 + ModeInterface 结构体 + 全局 extern
|   |-- mode_common.c                  [APP] 全局变量定义: g_current_mode, g_emergency_stop
|   |-- mode_manager.h                 [APP] 模式管理器 API 声明
|   |-- mode_manager.c                 [APP] 模式管理器: 按键→事件映射 + 模式切换
|   |-- mode_idle.c                    [APP] M0 待机调试: 10行 LCD 传感器显示
|   |-- mode_straight.c                [APP] M1 直线行驶: 速度PID + 编码器航向纠正
|   |-- mode_line_track.c             [APP] M2 灰度巡线: 三状态机 + 直角转弯
|   |-- mode_turn_test.c              [APP] M3 原地转弯: 90°/180°/360° 往返
|   |-- mode_square.c                 [APP] M4 正方形轨迹: 100cm×4边×3圈
|   |-- mode_angle_memory.c           [APP] M5 角度记忆: 锁定Yaw后自动pivot回正
|   |-- mode_position_memory.c        [APP] M6 位置记忆: 锁原点后几何导航回位
|   |-- mode_circle.c                 [APP] M7 顺时针圆弧: R=50cm 3圈
|   |-- mode_back_forth.c             [APP] M8 前进后退: ±100cm循环3次
|   |-- mode_pwm_calibrate.c          [APP] M9 PWM标定: 步进采稳态速度线性回归
|
|-- Control/                           [Control] 控制器层
|   |-- speed_controller.h             [Control] 双轮速度控制 API + 参数
|   |-- speed_controller.c             [Control] 双轮独立速度 PID 实现
|   |-- steer_controller.h             [Control] 灰度转向控制 API + 参数
|   |-- steer_controller.c             [Control] 灰度线位置 → 差速转向 PID 实现
|   |-- heading_controller.h           [Control] 航向控制 API + 参数 (备用)
|   |-- heading_controller.c           [Control] MPU6050 航向锁定 PID 实现 (备用)
|
|-- LIB/                               [LIB] 算法库
|   |-- pid.h                          [LIB] 通用 PID 算法 API + 结构体
|   |-- pid.c                          [LIB] 位置式 PID 实现 (积分分离+A/W+死区)
|
|-- BSP/                               [BSP] 板级驱动
|   |-- motor.h                        [BSP] TB6612FNG 驱动 API + 引脚宏 + PWM 参数
|   |-- motor.c                        [BSP] 电机控制: Init/SelfTest/BalanceTest/SetSpeed/Stop
|   |-- encoder.h                      [BSP] 编码器 API + 物理参数 (PPR/轮径/轮距)
|   |-- encoder.c                      [BSP] 编码器: Init/UpdateSpeed/工具函数
|   |-- grayscale.h                    [BSP] 灰度传感器 API + 8通道结构体
|   |-- grayscale.c                    [BSP] 灰度: 通道选择/位置加权/滑动窗口滤波
|   |-- mpu6050.h                      [BSP] MPU6050 寄存器宏 + 姿态数据类型 + API
|   |-- mpu6050.c                      [BSP] MPU6050: I2C/DMP 初始化 + Read_DMP
|   |-- key.h                          [BSP] 按键事件枚举 + 状态机 API
|   |-- key.c                          [BSP] 按键消抖 + 短按/长按/双击/超长按检测
|   |-- lcd_st7735s.h                  [BSP] ST7735S 命令/引脚/色彩宏 + API
|   |-- lcd_st7735s.c                  [BSP] ST7735S SPI 驱动 + 8x16 字库 + 绘图
|   |-- delay.h                        [BSP] SysTick 精确延时 API
|   |-- delay.c                        [BSP] delay_us/delay_ms 轮询实现
|   |-- i2c.c                          [BSP] 软件模拟 I2C (被 bsp_siic.h 封装)
|   |-- bsp_siic.h                     [BSP] 软 I2C 抽象接口 (pIICInterface_t)
|   |-- inv_mpu.c                      [BSP] InvenSense MPU6050 DMP 驱动 (第三方)
|   |-- inv_mpu.h                      [BSP] InvenSense MPU6050 DMP API
|   |-- inv_mpu_dmp_motion_driver.c    [BSP] InvenSense DMP 运动处理固件驱动
|   |-- inv_mpu_dmp_motion_driver.h    [BSP] InvenSense DMP 固件驱动 API
|   |-- dmpKey.h                       [BSP] DMP 固件密钥数组
|   |-- dmpmap.h                       [BSP] DMP 固件存储器映射表
|
|-- keil/                              [System] Keil 工程
|   |-- empty_LP_MSPM0G3507_nortos_keil.uvprojx  [System] Keil 工程文件
|   |-- empty_LP_MSPM0G3507_nortos_keil.uvoptx   [System] Keil 选项文件
|   |-- mspm0g3507.sct                 [System] 链接脚本 (分散加载)
|
|-- iar/                               [System] IAR 工程 (备用)
|   |-- startup_mspm0g350x_iar.c       [System] IAR 启动文件
|
|-- backup/                            [备份]
|   |-- empty_original.syscfg          [备份] 原始 syscfg 文件
|
|-- Docs/                              [文档]
|-- memory/                            [记忆]
```

---

## 3. 分层详细说明

### 3.1 应用层 (main.c + Mode/)

#### 3.1.1 main.c -- 主程序

主程序负责系统初始化、100Hz 主循环调度、中断服务。所有外设配置在 `.syscfg` 中完成，`main.c` 只做调度逻辑。

**全局变量**:

| 变量名                 | 类型                  | 说明                      | 读写者                                   |
| ---------------------- | --------------------- | ------------------------- | ---------------------------------------- |
| `g_sys_time_ms`      | `volatile uint32_t` | 系统运行毫秒计数          | SysTick ISR 写入, 全部读取               |
| `g_enc_left_pulses`  | `volatile int32_t`  | 左轮编码器累计脉冲        | GROUP1 ISR 写入, main 循环原子快照后清零 |
| `g_enc_right_pulses` | `volatile int32_t`  | 右轮编码器累计脉冲        | GROUP1 ISR 写入, main 循环原子快照后清零 |
| `g_enc_left_delta`   | `volatile int32_t`  | 左轮增量脉冲 (10ms窗口)   | main 循环写入, 模式层读取                |
| `g_enc_right_delta`  | `volatile int32_t`  | 右轮增量脉冲 (10ms窗口)   | main 循环写入, 模式层读取                |
| `g_gs_values[8]`     | `uint16_t`          | 灰度8通道原始值           | `Sensor_Update()` 写入                 |
| `g_gs_position`      | `int16_t`           | 灰度线位置 (-100~+100)    | `Sensor_Update()` 写入                 |
| `g_gs_line_detected` | `uint8_t`           | 是否检测到线 (1=有/0=无)  | `Sensor_Update()` 写入                 |
| `g_yaw`              | `float`             | 偏航角 (度)               | GROUP1 ISR (Read_DMP) 写入               |
| `g_pitch`            | `float`             | 俯仰角 (度)               | GROUP1 ISR (Read_DMP) 写入               |
| `g_roll`             | `float`             | 横滚角 (度)               | GROUP1 ISR (Read_DMP) 写入               |
| `g_pwm_left`         | `int16_t`           | 左轮当前 PWM (调试显示用) | 模式 update 写入                         |
| `g_pwm_right`        | `int16_t`           | 右轮当前 PWM (调试显示用) | 模式 update 写入                         |

**函数详解**:

**`main()`** -- 主函数, 无参数, 无返回值 (死循环)

调用顺序:

1. `System_Init()` -- 硬件初始化 + 模式管理器初始化
2. 主循环 (while(1)): 等待 SysTick 驱动 10ms 节拍
   - `Sensor_Update()` -- 灰度传感器采集
   - 编码器脉冲原子快照 (关中断 → 读累计值 → 清零 → 恢复中断)
   - `Key_Scan()` -- 按键扫描
   - `ModeMgr_HandleKey()` -- 按键事件映射
   - `mode_if->update(dt)` -- 当前模式更新
   - `mode_if->is_done()` -- 判断模式是否完成
   - LED 状态指示 (待机慢闪 1Hz / 运行快闪 5Hz / 急停常亮)

**`System_Init()`** -- 初始化, 无参数, 无返回值

初始化顺序:

1. `SYSCFG_DL_init()` -- SysConfig 生成的硬件初始化 (GPIO/时钟/I2C/UART/SysTick/PWM)
2. `LCD_Init()` -- ST7735S TFT 初始化
3. `Motor_Init()` -- 电机驱动引脚初始化
4. `Encoder_Init()` -- 编码器软件状态清零
5. `Grayscale_Init()` -- 灰度传感器软件状态清零
6. `MPU6050_initialize()` + `DMP_Init()` -- 陀螺仪 I2C 初始化 + DMP 固件加载
7. `Key_Init()` -- 按键状态机初始化
8. `Motor_SelfTest()` -- 电机自检
9. `Motor_BalanceTest()` -- 双轮同步测试 (测动力比)
10. `ModeMgr_Init()` -- 模式管理器初始化
11. 启动画面显示 (LCD 显示版本信息 1000ms)
12. `NVIC_EnableIRQ(GPIOA_INT_IRQn)` + `__enable_irq()` -- 使能中断

**`Sensor_Update()`** -- 传感器数据采集, 无参数/无返回值, 每 10ms 调用一次

- 调用 `Grayscale_Update()` 从八路灰度读取通道值、计算线位置、滑动窗口滤波
- 将结果复制到全局缓存 `g_gs_*`
- MPU6050 数据在 GROUP1 ISR 中已更新, 不在此函数中处理

**`GROUP1_IRQHandler()`** -- GPIOA 共享中断服务, 无参数/无返回值, 硬件触发

触发源: PA25 (左编码器 A相, 双边沿), PA26 (右编码器 A相, 双边沿), PA27 (MPU6050 INT, 下降沿)

处理流程:

1. 读 `DL_GPIO_getEnabledInterruptStatus()` 获取所有待处理中断标志
2. **编码器优先路径**: 先处理 PA25/PA26 的脉冲计数 (`g_enc_left/right_pulses++` + 清标志), 放 MPU6050 的 `Read_DMP()` 前面, 缩短中断处理窗口, 减少丢脉冲
3. **MPU6050 慢速路径**: 处理 PA27 DMP 数据就绪, 调用 `Read_DMP()` 更新 `g_yaw/g_pitch/g_roll`

**`SysTick_Handler()`** -- SysTick 中断, 无参数/无返回值, 1ms 周期

- `g_sys_time_ms += 1` -- 累加系统毫秒时间戳
- SysTick 周期 = 80000 / 80MHz = 1ms

#### 3.1.2 Mode/mode_common.h/c -- 模式公共接口

**`ModeID` 枚举**:

| 枚举值                | 数值 | 含义         |
| --------------------- | ---- | ------------ |
| `MODE_IDLE`          | 0    | 待机调试     |
| `MODE_STRAIGHT`      | 1    | 直线行驶     |
| `MODE_TRACE`         | 2    | 灰度巡线     |
| `MODE_TURN_TEST`     | 3    | 原地转弯测试 |
| `MODE_SQUARE`        | 4    | 正方形轨迹   |
| `MODE_ANGLE_MEMORY`  | 5    | 角度记忆     |
| `MODE_POSITION_MEMORY`| 6   | 位置记忆     |
| `MODE_CIRCLE`        | 7    | 顺时针圆弧   |
| `MODE_BACK_FORTH`    | 8    | 前进后退     |
| `MODE_PWM_CALIBRATE` | 9    | PWM标定      |
| `MODE_COUNT`         | 10   | 模式总数     |

**`ModeInterface` 结构体** -- 定义每种驾驶模式必须实现的四个虚函数 + 一个名称字段:

| 字段        | 类型                   | 说明                                   |
| ----------- | ---------------------- | -------------------------------------- |
| `init`    | `void (*)(void)`     | 模式初始化, 进入模式时调用一次         |
| `update`  | `void (*)(float dt)` | 模式更新, 每 10ms 调用一次,`dt`=0.01 |
| `is_done` | `uint8_t (*)(void)`  | 判断模式是否完成, 返回 1=完成/0=运行中 |
| `stop`    | `void (*)(void)`     | 模式停止, 退出或急停时调用             |
| `name`    | `const char *`       | 模式显示名称                           |

**全局状态变量** (在 `mode_common.c` 中定义):

| 变量                 | 类型                 | 说明                             |
| -------------------- | -------------------- | -------------------------------- |
| `g_current_mode`   | `ModeID`           | 当前活动模式ID, 初始值 MODE_IDLE |
| `g_emergency_stop` | `volatile uint8_t` | 急停标志, 1=急停状态             |
| `g_led_counter`    | `uint8_t`          | LED 闪烁计数器                   |

`Mode_GetInterface(ModeID mode)` -- 根据模式 ID 返回对应的 `ModeInterface` 指针, 入参为模式 ID, 返回常量结构体指针。

#### 3.1.3 Mode/mode_manager.c/h -- 模式管理器

**模式管理器**负责按键事件到模式操作的映射, 维护模式间切换状态。

**函数详解**:

**`ModeMgr_Init()`** -- 初始化模式管理器, 无参数/无返回值

- 设置当前模式为 `MODE_IDLE`, 运行状态为停止, 急停标志为 0
- 调用 M0 的 `init()` 显示待机界面

**`ModeMgr_HandleKey(KeyEvent event)`** -- 处理按键事件, 入参为按键事件类型, 无返回值

按键事件映射表:

| 按键事件               | 操作      | 说明                                                  |
| ---------------------- | --------- | ----------------------------------------------------- |
| `KEY_EVENT_SHORT`    | 启动/停止 | 运行中→停止并重新初始化; 停止中→启动当前模式        |
| `KEY_EVENT_LONG`     | 切换模式  | 停止当前模式 → 循环切换到下一个模式 (M0→M1→M2→M3→...→M9→M0) |
| `KEY_EVENT_DOUBLE`   | 紧急停车  | 停止当前模式 → 急停标志置1 → 切回 M0                |
| `KEY_EVENT_VERYLONG` | 强制回 M0 | 停止当前模式 → 清除急停 → 切回 M0 待机              |

**`ModeMgr_GetName()`** -- 获取当前模式显示名称, 无入参, 返回 `const char *`

**`ModeMgr_IsRunning()`** -- 检查当前模式是否运行中, 无入参, 返回 `uint8_t` (1=运行)

#### 3.1.4 Mode/mode_idle.c -- M0 待机调试

**功能**: LCD 10 行显示所有传感器数据, 用于系统状态监控和调试。

**LCD 布局** (128x160, 8x16字体):

| 行号 | Y坐标 | 内容                        | 颜色        |
| ---- | ----- | --------------------------- | ----------- |
| 0    | 0     | 标题栏 "SMART CAR"          | 蓝底白字    |
| 1    | 16    | 系统状态 (STOP/RUN/E-STOP!) | 绿/黑/红    |
| 2    | 32    | 左编码器累计脉冲            | 黑字白底    |
| 3    | 48    | 右编码器累计脉冲            | 黑字白底    |
| 4    | 64    | 累计行驶距离 (米)           | 黑字白底    |
| 5    | 80    | 偏航角+俯仰角 (度)          | 黑/灰字白底 |
| 6    | 96    | MPU6050 状态 (OK/OFF)       | 绿/红字白底 |
| 7    | 112   | 双电机 PWM 值               | 黑/灰字白底 |
| 8    | 128   | 陀螺仪 Z 轴角速率 (dps)     | 黑/灰字白底 |
| 9    | 144   | 按键实时状态+模式+运行位    | 绿/灰字白底 |

**函数详解**:

- `init()`: 停止电机, 清零累计脉冲, 绘制全屏
- `update(float dt)`: 累加编码器脉冲, 每 200ms (20个周期) 刷新 LCD
- `is_done()`: 始终返回 0 (永不自动完成)
- `stop()`: 停止电机

M0 是所有子绘制函数 (`_DrawTitle/_DrawStatus/_DrawEncL/_DrawEncR/_DrawDist/_DrawYawPitch/_DrawMpu/_DrawPwm/_DrawGyroZ/_DrawKey`) 通过 `_DrawAll()` 统一调用的。

#### 3.1.5 Mode/mode_straight.c -- M1 直线行驶

**功能**: 小车前进指定距离, 使用速度 PID (内环) + 编码器航向纠正 (外环) 保持直线。

**控制架构**:

```
目标速度 (cm/s)
    |
    +---> 速度 PID (内环, 每轮独立) ---> PWM 输出
    |
编码器航向纠正 (外环):
  1. 编码器实测 vL, vR → ω = (vR-vL)/轮距 → 角速率 (deg/s)
  2. P 控制器: 角速率 × Kp = 目标速度修正值
  3. correction 叠加到左右轮目标速度上:
     left_target  = base_speed + correction
     right_target = base_speed - correction
```

**M1 期间关闭 MPU6050 中断**: 航向纠正完全依靠编码器测速, 关闭 MPU6050 中断可消除 I2C 竞争, 将编码器丢脉冲率从约 30% 降低到可忽略水平。

**可调参数**:

| 参数宏                         | 默认值 | 可调范围 | 调大影响                     | 调小影响                    |
| ------------------------------ | ------ | -------- | ---------------------------- | --------------------------- |
| `STRAIGHT_TARGET_DIST_CM`    | 200    | 10~500   | 行驶更远                     | 行驶更近                    |
| `STRAIGHT_TARGET_SPEED_CM_S` | 60     | 10~100   | 速度更快 (可能打滑)          | 速度更慢 (更稳)             |
| `STRAIGHT_TIMEOUT_S`         | 15     | 5~60     | 允许更长时间完成             | 更早触发超时停止            |
| `STRAIGHT_STALL_MS`          | 500    | 200~2000 | 堵转检测更宽松               | 堵转检测更灵敏              |
| `PWM_OFFSET`                 | 120    | 50~200   | 所有速度段 PWM 基准增大      | 基准减小 (低速可能无力)     |
| `PWM_SLOPE`                  | 9.1    | 5~15     | 每 cm/s 需要的 PWM 更多      | 需要的 PWM 更少             |
| `TRACK_WIDTH_MM`             | 220    | 200~240  | 角速率计算值更小 (纠正更弱)  | 角速率计算值更大 (纠正更强) |
| `ENC_HEADING_KP`             | 0.2    | 0.05~0.5 | 纠正更强 (可能震荡)          | 纠正更弱 (可能跑偏)         |
| `ENC_HEADING_DEADZONE_DEG_S` | 3.0    | 1~10     | 死区更大 (小偏差不纠正)      | 死区更小 (敏感)             |
| `ENC_HEADING_MAX_CORRECTION` | 10.0   | 5~30     | 单轮最大速度差更大           | 最大速度差更小              |
| `PWM_BALANCE_L_MINUS_R`      | 0      | -50~+50  | 左轮 PWM 减少 (补偿左轮偏强) | 左轮 PWM 增加               |
| `DECEL_CM_S2`                | 25     | 10~50    | 减速更平缓 (滑行更远)        | 减速更急 (可能点头)         |
| `MIN_SPEED_END_CM_S`         | 12     | 5~20     | 终点速度更高 (滑行更多)      | 终点速度更低 (可能低速跑偏) |

**停止原因枚举**:

| g_stop_reason | 含义                             |
| ------------- | -------------------------------- |
| 0             | 距离到达 (正常停止)              |
| 1             | 超时 (TIMEOUT)                   |
| 2             | 堵转 (STALL, 500ms 无编码器脉冲) |

**函数详解**:

- `init()`: 根据目标速度计算动态 BASE_PWM (`OFFSET + SLOPE * speed`), 初始化速度控制器, 清零状态变量, 关闭 MPU6050 中断, 显示启动界面
- `update(float dt)`: 依次执行: 编码器更新 → 航向纠正计算 → 终点减速 → 设置差速目标 → 速度 PID → 驱动电机 → LCD 刷新 (200ms)
- `is_done()`: 返回 1 的条件: (距离到达) OR (超时) OR (堵转)
- `stop()`: 刹车, 恢复 MPU6050 中断, LCD 显示停止原因 + 左右轮行程对比 (L/R比, 用于诊断硬件动力不平衡)

#### 3.1.6 Mode/mode_line_track.c -- M2 灰度巡线

**功能**: 小车沿黑线行驶, 遇到直角弯自动转向, 实现长方形轨迹 (120cm x 90cm)。

**三状态机**:

```
           丢线 > 120ms
  FOLLOW ---------------> FWD (直行过弯心)
    ^                       |
    | 线回来 or 旋转到位     |
    +------------------- TURN (原地旋转 ~82度)
            80ms后
```

**状态转换逻辑**:

1. **FOLLOW (正常巡线)**:

   - 灰度位置偏差 → 转向 PID → 差速修正
   - 位置偏差大于 30 → 自动降速 (从 30cm/s 降为 18cm/s)
   - 丢线时开始计时, 超过 120ms → 判定为直角弯 → 进入 FWD
2. **FWD (直行过弯心)**:

   - 以慢速 (18cm/s) 直行 80ms, 让车身越过弯心, 给旋转留空间
   - 80ms 后 → 进入 TURN
3. **TURN (原地旋转)**:

   - 左右轮反向驱动: 右转时左轮正转+右轮反转, 左转时反之
   - 通过编码器角速率累积旋转角度
   - 旋转达到 82 度 OR 线已回来 → 回到 FOLLOW

**可调参数**:

| 参数宏                    | 默认值 | 可调范围 | 调大影响                        | 调小影响              |
| ------------------------- | ------ | -------- | ------------------------------- | --------------------- |
| `TRACE_FAST_SPEED_CM_S` | 30     | 15~50    | 直道更快                        | 直道更慢 (更稳)       |
| `TRACE_SLOW_SPEED_CM_S` | 18     | 10~25    | 弯道更快 (可能冲出)             | 弯道更慢 (更稳)       |
| `TRACE_TURN_SPEED_CM_S` | 20     | 10~30    | 旋转更快                        | 旋转更慢 (更精确)     |
| `CORNER_LOST_MS`        | 120    | 80~200   | 更难判定为直角弯 (需要更久丢线) | 更容易误判为直角弯    |
| `CORNER_TARGET_DEG`     | 82     | 75~90    | 旋转更多 (接近90度)             | 旋转更少 (留更多余量) |
| `CORNER_FWD_MS`         | 80     | 40~150   | 直行更多 (过弯心更多)           | 直行更少 (可能撞线)   |
| `TRACE_TIMEOUT_S`       | 60     | 10~120   | 允许更长时间跑完                | 更早超时              |
| `PWM_OFFSET`            | 120    | 同 M1    | 同 M1                           | 同 M1                 |
| `PWM_SLOPE`             | 9.1    | 同 M1    | 同 M1                           | 同 M1                 |

**函数详解**:

- `init()`: 初始化速度控制器 + 转向控制器, 设置初始状态为 FOLLOW, MPU6050 中断保持开启 (LCD 显示 Yaw 但不参与控制)
- `update(float dt)`: 编码器更新 → 状态机分发 (FOLLOW/FWD/TURN) → 速度 PID → 驱动电机 → LCD 刷新 (200ms, 显示状态/速度/灰度可视化/Yaw/距离)
- `is_done()`: 仅以超时判断 (60s)
- `stop()`: 停止速度控制 + 转向控制 + 电机

#### 3.1.7 Mode/mode_turn_test.c -- M3 原地转弯测试

**功能**: 小车原地 pivot 旋转指定角度, 然后反向旋转回原位, 验证 MPU6050 陀螺仪角度环控制精度。

**测试序列**:

1. 锁定当前 Yaw 为初始角度
2. 原地左转 90度 (左轮反转 + 右轮正转) → 到达后反向旋转回初始角度
3. 原地左转 180度 → 反向旋转回初始角度
4. 原地左转 360度 → 反向旋转回初始角度
5. LCD 显示每次旋转的角度误差 (目标角度 vs 实测累计角度)

**控制方式**: 陀螺仪 Yaw 角度闭环 PID, 目标角度与当前 Yaw 的偏差经 PID 转换为差速, 左右轮反向驱动实现原地 pivot 旋转。

**`is_done()`**: 所有角度往返测试完成 (或超时 60s)。

#### 3.1.8 Mode/mode_square.c -- M4 正方形轨迹

**功能**: 小车沿正方形轨迹行驶, 直行 100cm 后原地右转 90度, 重复 4 边为一圈, 共 3 圈。验证走直线与转 90 度组合动作的累计精度。

**控制架构**:

```
正方形状态机:
  STRAIGHT (直行) → 速度 PID + 编码器航向纠正
    | distance >= 100cm
    v
  TURN (原地右转90度) → 陀螺仪 Yaw 角度闭环
    | Yaw 累计 >= 90度
    v
  STRAIGHT (下一边) ... 直到 4边×3圈完成
```

**`is_done()`**: 3 圈全部完成 (或超时 120s)。

#### 3.1.9 Mode/mode_angle_memory.c -- M5 角度记忆

**功能**: 进入模式时锁定当前 Yaw 角度为参考值, 之后持续监控。若外力将小车推偏 (Yaw 偏离超过死区阈值), 小车自动原地 pivot 旋转回参考角度。持续运行 60s 后自动退出。

**控制方式**:

- 循环检测 `|current_yaw - locked_yaw| > deadband`
- 超出阈值 → 陀螺仪角度 PID 闭环原地旋转回正
- 回到死区范围内 → 停止旋转, 继续监控

**`is_done()`**: 运行 60s 后自动完成。

#### 3.1.10 Mode/mode_position_memory.c -- M6 位置记忆

**功能**: 进入模式时锁定当前位置为原点 `(x=0, y=0, theta=0)`。若外力将小车推走, 小车通过编码器累积位姿 (odometry) 感知位移, 然后使用几何导航 (atan2 计算目标航向 + 直线行驶 + 原地旋转纠正) 自动回到原点。持续监控 60s。

**导航算法**:

```
1. 累积编码器 odometry 计算当前位置 (x, y)
2. 检测偏离原点超过阈值 → 触发回位
3. 计算回位向量:
   target_heading = atan2(-y, -x)  // 指向原点
   distance = sqrt(x^2 + y^2)
4. 原地旋转对齐 target_heading → 直线行驶 distance → 原地旋转对齐初始 theta
```

**`is_done()`**: 运行 60s 后自动完成。

#### 3.1.11 Mode/mode_circle.c -- M7 顺时针圆弧

**功能**: 小车沿顺时针圆弧行驶 R=50cm 半径的圆周, 共 3 圈。每完成一圈, PB22 LED 亮 3 秒作为圈完成指示。`ARC_RADIUS_CM` 参数可调。

**控制原理**: 差速圆弧:

```
左轮速度 = base_speed * (1 + track_width/(2*radius))
右轮速度 = base_speed * (1 - track_width/(2*radius))
```

即左轮速度快于右轮速度, 小车自然走出顺时针圆弧。通过累计编码器里程估算已行驶弧长, 弧长 `>= 2*PI*RADIUS` 计为一圈完成。

**`is_done()`**: 3 圈完成 (或超时 120s)。

#### 3.1.12 Mode/mode_back_forth.c -- M8 前进后退

**功能**: 小车前进 100cm → 停车 1s → 后退 100cm → 停车 1s, 循环 3 次。验证正转与反转方向下编码器距离控制的对称精度。

**控制方式**:

- 前进阶段: 速度 PID 直行, 目标方向 FWD, 目标距离 +100cm
- 停止阶段: 刹车等待 1s
- 后退阶段: 速度 PID 直行, 目标方向 REV, 目标距离 -100cm
- 每次到达目标距离自动切换阶段

**`is_done()`**: 3 次前进后退循环完成 (或超时 60s)。

#### 3.1.13 Mode/mode_pwm_calibrate.c -- M9 PWM标定

**功能**: 固定 PWM 值从 200 步进到 700 (步进间隔 50), 每个 PWM 档位采集稳态速度 (cm/s)。对所有 (PWM, speed) 数据点进行线性回归, 计算出电机的 OFFSET (启动死区 PWM) 和 SLOPE (每 cm/s 需要的 PWM 增量), 用于更新 `PWM_OFFSET` 和 `PWM_SLOPE` 参数。

**标定流程**:

```
for pwm = 200 to 700 step 50:
  1. 设置双轮固定 PWM (直行)
  2. 等待 500ms 加速到稳态
  3. 采集 500ms 内编码器速度, 取平均值
  4. 记录 (pwm, average_speed) 数据点

对所有数据点做线性回归: speed = SLOPE_INV * pwm - OFFSET_INV
反算: pwm = OFFSET + SLOPE * speed
```

**`is_done()`**: 所有 PWM 档位采集完成, LCD 显示回归结果 (OFFSET / SLOPE)。

---

### 3.2 控制层 (Control/)

#### 3.2.1 Control/speed_controller.c/h -- 双轮速度控制器

**功能**: 左右轮独立速度 PID 控制, 带 EMA 滤波和 PWM 斜率限制。

**物理参数** (统一定义在 `encoder.h`):

- `WHEEL_DIAMETER_MM = 68` (轮胎直径)
- `ENCODER_PPR = 414` (双边沿每转脉冲)
- `ENCODER_MM_PER_PULSE = 0.517` (每脉冲毫米数, 标定值)

**速度 PID 参数**:

| 参数                     | 默认值   | 说明                             |
| ------------------------ | -------- | -------------------------------- |
| `SPEED_KP`             | 16.0     | 比例增益: 增大以快速匹配目标速度 |
| `SPEED_KI`             | 2.0      | 积分增益: 消除稳态误差           |
| `SPEED_KD`             | 0.0      | 微分增益 (当前未使用)            |
| `SPEED_DEADBAND`       | 0.5 cm/s | 死区: 小偏差不调节               |
| `SPEED_OUTPUT_MAX`     | 550      | PWM 最大增量                     |
| `SPEED_OUTPUT_MIN`     | -300     | PWM 最大减量                     |
| `SPEED_INTEGRAL_MAX`   | 400      | 积分上限 (Anti-Windup)           |
| `SPEED_INTEGRAL_MIN`   | -250     | 积分下限                         |
| `SPEED_SEP_THRESHOLD`  | 20 cm/s  | 偏差超过此值禁用积分 (积分分离)  |
| `SPEED_EMA_ALPHA`      | 0.4      | EMA 滤波系数 (0~1, 越小越平滑)   |
| `SPEED_PWM_SLEW_LIMIT` | 200      | PWM 斜率限制 (每周期最大变化量)  |

**`SpeedController` 结构体** (单轮):

| 字段                  | 类型               | 说明                            |
| --------------------- | ------------------ | ------------------------------- |
| `pid`               | `PID_Controller` | PID 控制器实例                  |
| `pulse_count`       | `int32_t`        | 脉冲累计值                      |
| `last_pulse_count`  | `int32_t`        | 上次快照                        |
| `direction`         | `int16_t`        | 当前方向 (1=正转/-1=反转)       |
| `raw_speed_cm_s`    | `float`          | 原始速度 (cm/s)                 |
| `filtered_speed`    | `float`          | EMA 滤波后速度                  |
| `total_distance_mm` | `float`          | 累计行驶距离 (mm, 浮点避免截断) |
| `base_pwm`          | `int16_t`        | 开环基准 PWM                    |
| `pid_correction`    | `int16_t`        | PID 修正量                      |
| `current_pwm`       | `int16_t`        | 当前 PWM 输出 (0~999)           |
| `enabled`           | `uint8_t`        | 是否使能 PID                    |

**`DualSpeedController` 结构体**:

| 字段                               | 类型                | 说明                          |
| ---------------------------------- | ------------------- | ----------------------------- |
| `left` / `right`               | `SpeedController` | 左右轮独立控制器              |
| `target_speed_cm_s`              | `float`           | 统一目标速度 (直行模式)       |
| `left_target` / `right_target` | `float`           | 左右轮各自目标速度 (差速模式) |
| `mode`                           | `uint8_t`         | 0=直行模式, 1=差速模式        |

**IMA 滤波** (Exponential Moving Average):

```
filtered_speed = EMA_ALPHA * raw_speed_cm_s + (1 - EMA_ALPHA) * filtered_speed
```

EMA_ALPHA = 0.4, 即新速度占 40% 权重, 旧滤波值占 60% 权重, 有效抑制编码器噪声。

**PWM 斜率限制**: 每次 PID 周期 (10ms) PWM 变化量最多为 ±200, 防止电机突然加速或减速造成机械冲击。

**API 函数**:

| 函数                                          | 入参                       | 返回值  | 说明                       |
| --------------------------------------------- | -------------------------- | ------- | -------------------------- |
| `Speed_Init(sc, base_pwm)`                  | 控制器指针 + 基准 PWM      | void    | 初始化双轮控制器           |
| `Speed_SetTarget(sc, speed_cm_s)`           | 控制器指针 + 目标速度      | void    | 设置直行目标速度           |
| `Speed_SetDifferential(sc, left, right)`    | 控制器指针 + 左右目标速度  | void    | 设置差速目标               |
| `Speed_UpdateEncoders(sc, ...)`             | 控制器指针 + 脉冲数 + 方向 | void    | 更新编码器数据             |
| `Speed_ControlUpdate(sc, dt, pwm_a, pwm_b)` | 控制器指针 + dt + 输出指针 | void    | 执行一次 PID 控制          |
| `Speed_Stop(sc)`                            | 控制器指针                 | void    | 停止控制 (清零 + 重置 PID) |
| `Speed_SetEnabled(sc, enabled)`             | 控制器指针 + 使能标志      | void    | 使能/禁用 PID              |
| `Speed_ResetDistance(sc)`                   | 控制器指针                 | void    | 重置累计距离               |
| `Speed_GetLeftDistance(sc)`                 | 控制器指针                 | int32_t | 左轮行驶距离 (mm)          |
| `Speed_GetRightDistance(sc)`                | 控制器指针                 | int32_t | 右轮行驶距离 (mm)          |
| `Speed_GetAverageDistance(sc)`              | 控制器指针                 | int32_t | 平均行驶距离 (mm)          |
| `Speed_GetLeftSpeed_x10(sc)`                | 控制器指针                 | int16_t | 左轮滤波速度 (cm/s x10)    |
| `Speed_GetRightSpeed_x10(sc)`               | 控制器指针                 | int16_t | 右轮滤波速度 (cm/s x10)    |

#### 3.2.2 Control/steer_controller.c/h -- 转向控制器

**功能**: 将灰度传感器的线位置偏差通过 PID 转换为左右轮速度差, 实现巡线纠偏。

**PID 参数**:

| 参数                    | 默认值   | 说明                            |
| ----------------------- | -------- | ------------------------------- |
| `STEER_KP`            | 2.5      | 比例增益                        |
| `STEER_KI`            | 0.1      | 积分增益                        |
| `STEER_KD`            | 0.5      | 微分增益                        |
| `STEER_DEADBAND`      | 1.0      | 死区 (线位置偏差小于此值不调节) |
| `STEER_OUTPUT_MAX`    | 300 mm/s | 最大速度差输出                  |
| `STEER_SEP_THRESHOLD` | 30.0     | 偏差大时禁用积分                |

**控制原理**:

- setpoint = 0 (目标线在正中)
- current_value = line_position (正值=偏右, 负值=偏左)
- PID 输出 = 速度差 (mm/s), 正值=左轮加速/右轮减速
- 丢线时保持上次输出, 重置积分防止 Windup

**API 函数**:

| 函数                                     | 入参                              | 返回值       | 说明             |
| ---------------------------------------- | --------------------------------- | ------------ | ---------------- |
| `Steer_Init(st)`                       | 控制器指针                        | void         | 初始化转向控制器 |
| `Steer_Compute(st, pos, detected, dt)` | 控制器指针 + 位置 + 检测标志 + dt | float (mm/s) | 执行转向 PID     |
| `Steer_SetEnabled(st, enabled)`        | 控制器指针 + 使能标志             | void         | 使能/禁用        |
| `Steer_Reset(st)`                      | 控制器指针                        | void         | 重置 PID 状态    |
| `Steer_GetDifferential(st)`            | 控制器指针                        | float        | 获取当前速度差   |

#### 3.2.3 Control/heading_controller.c/h -- 航向控制器 (备用)

**功能**: 基于 MPU6050 陀螺仪偏航角的 PID 航向锁定, 用于直线行驶的航向保持。当前主要用于备用, M1 直线行驶采用编码器航向纠正方案。

**PID 参数**:

| 参数                   | 默认值   | 说明       |
| ---------------------- | -------- | ---------- |
| `HEADING_KP`         | 6.0      | 比例增益   |
| `HEADING_KI`         | 0.05     | 积分增益   |
| `HEADING_KD`         | 0.3      | 微分增益   |
| `HEADING_DEADBAND`   | 0.5 度   | 死区       |
| `HEADING_OUTPUT_MAX` | 200 mm/s | 最大速度差 |

**控制原理**:

- 记录初始偏航角为参考方向
- 每次计算当前 Yaw 与参考方向的偏差
- 偏差通过 PID 转换为速度差修正
- 角度偏差计算带 360 度环绕处理 (NormalizeAngle)

**API 函数**:

| 函数                             | 入参                      | 返回值 | 说明          |
| -------------------------------- | ------------------------- | ------ | ------------- |
| `Heading_Init(hc)`             | 控制器指针                | void   | 初始化        |
| `Heading_Lock(hc, yaw)`        | 控制器指针 + 当前 Yaw     | void   | 锁定当前航向  |
| `Heading_SetTarget(hc, yaw)`   | 控制器指针 + 目标 Yaw     | void   | 设置目标航向  |
| `Heading_Compute(hc, yaw, dt)` | 控制器指针 + 当前Yaw + dt | float  | 航向 PID 计算 |
| `Heading_SetEnabled(hc, en)`   | 控制器指针 + 使能位       | void   | 使能/禁用     |
| `Heading_Reset(hc)`            | 控制器指针                | void   | 重置          |
| `Heading_GetDifferential(hc)`  | 控制器指针                | float  | 获取速度差    |
| `Heading_GetError(hc)`         | 控制器指针                | float  | 获取角度误差  |

---

### 3.3 算法库 (LIB/)

#### 3.3.1 LIB/pid.c/h -- 通用 PID 控制器

**PID 算法类型**: 位置式 PID, 带积分分离、Anti-Windup、死区、输出限幅。

**公式**:

```
error = setpoint - current_value

if |error| < deadband → 输出保持不变

P_term = Kp * error
I_term = integral   (积分累加后钳位到 [integral_min, integral_max])
D_term = Kd * (error - prev_error) / dt

output = P_term + I_term + D_term   (然后钳位到 [output_min, output_max])
```

**特性**:

- 死区 (Deadband): 偏差小于阈值不调节, 防止小偏差抖动
- 积分分离 (Separation): 偏差大于 `sep_threshold` 时禁用积分, 防止大偏差积分 Windup
- Anti-Windup: 积分项钳位到 `[integral_min, integral_max]`
- 首周期跳过 D 项: `first_cycle` 标志避免初始时刻微分突变

**`PID_Config` 结构体**:

| 字段                 | 类型      | 说明         |
| -------------------- | --------- | ------------ |
| `Kp`               | `float` | 比例增益     |
| `Ki`               | `float` | 积分增益     |
| `Kd`               | `float` | 微分增益     |
| `deadband`         | `float` | 死区范围     |
| `output_max/min`   | `float` | 输出限幅     |
| `integral_max/min` | `float` | 积分限幅     |
| `sep_threshold`    | `float` | 积分分离阈值 |

**`PID_Controller` 结构体**:

| 字段              | 类型           | 说明                  |
| ----------------- | -------------- | --------------------- |
| `cfg`           | `PID_Config` | 参数配置 (可在线修改) |
| `setpoint`      | `float`      | 目标值                |
| `current_value` | `float`      | 当前测量值            |
| `error`         | `float`      | 本次偏差              |
| `prev_error`    | `float`      | 上次偏差 (用于 D 项)  |
| `integral`      | `float`      | 积分累积值            |
| `output`        | `float`      | PID 输出              |
| `first_cycle`   | `uint8_t`    | 首周期标志            |

**API 函数**:

| 函数                                | 入参                     | 返回值 | 说明                     |
| ----------------------------------- | ------------------------ | ------ | ------------------------ |
| `PID_Init(pid, cfg)`              | 控制器指针 + 参数配置    | void   | 初始化控制器             |
| `PID_SetSetpoint(pid, sp)`        | 控制器指针 + 目标值      | void   | 设置目标值               |
| `PID_Compute(pid, val, dt)`       | 控制器指针 + 测量值 + dt | float  | 执行一次 PID 计算        |
| `PID_Reset(pid)`                  | 控制器指针               | void   | 重置状态 (清零积分/误差) |
| `PID_SetTunings(pid, Kp, Ki, Kd)` | 控制器指针 + 新参数      | void   | 在线修改 PID 参数        |
| `PID_GetError(pid)`               | 控制器指针               | float  | 获取当前偏差             |
| `PID_GetOutput(pid)`              | 控制器指针               | float  | 获取当前输出             |

---

### 3.4 板级驱动 (BSP/)

#### 3.4.1 BSP/motor.c/h -- TB6612FNG 电机驱动

**TB6612FNG 控制真值表** (单通道):

| IN1 | IN2 | STBY | PWM | 输出状态                        |
| --- | --- | ---- | --- | ------------------------------- |
| 0   | 0   | x    | x   | 短路刹车 (电机两端短接 GND)     |
| 1   | 1   | x    | x   | 短路刹车                        |
| 1   | 0   | 1    | P   | 正转 (CW), 速度 = PWM 占空比    |
| 0   | 1   | 1    | P   | 反转 (CCW), 速度 = PWM 占空比   |
| x   | x   | 0    | x   | 待机 (H 桥高阻态, 电机惯性滑行) |

**引脚映射**:

| 信号 | MCU 引脚 | 方向/功能                |
| ---- | -------- | ------------------------ |
| PWMA | PA8      | TIMA0 CCP0, 左轮 PWM     |
| PWMB | PA9      | TIMA0 CCP1, 右轮 PWM     |
| AIN1 | PB4      | 左轮方向 IN1             |
| AIN2 | PB5      | 左轮方向 IN2             |
| BIN1 | PB6      | 右轮方向 IN1             |
| BIN2 | PB7      | 右轮方向 IN2             |
| STBY | PA12     | 待机控制 (0=待机/1=工作) |

**PWM 参数**:

- 定时器: TIMA0, 边沿对齐 PWM
- 时钟: BUSCLK / 8 = 4MHz (@32MHz BUSCLK)
- 周期: 1000 计数 → 频率 4kHz
- 占空比范围: 0 (=0%) ~ 999 (=99.9%)

**Motor B 方向反转适配**: 实测右轮物理接线方向与左轮相反, 代码在 `Motor_Set_Speed()` 中交换了 BIN1/BIN2 控制逻辑 (`FWD → BIN1=0, BIN2=1`), 调用者无需关心此差异。

**右轮启动补偿**: `MOTOR_B_STARTUP_BOOST = 18` (额外 PWM) 持续 3 周期 (30ms)。原因: 实测右轮启动响应比左轮慢, 导致初始瞬态左偏, 通过启动时给右轮额外 PWM 补偿抵消。

**API 函数**:

| 函数                                                | 入参                      | 返回值  | 说明                                    |
| --------------------------------------------------- | ------------------------- | ------- | --------------------------------------- |
| `Motor_Init()`                                    | 无                        | void    | 初始化: 全部控制引脚拉低, PWM 清零      |
| `Motor_SelfTest()`                                | 无                        | void    | 电机自检: 依次短时驱动两电机各 500ms    |
| `Motor_BalanceTest(pwm, balance_l)`               | 测试 PWM + 补偿量输出指针 | void    | 双轮同步测试: 同PWM跑500ms, 算L/R脉冲比 |
| `Motor_Set_Speed(speed_a, speed_b, dir_a, dir_b)` | 速度(0-999) + 方向常量    | void    | 设置双电机速度和方向                    |
| `Motor_Stop()`                                    | 无                        | void    | 紧急停止: PWM清零 + 方向刹车 + 待机     |
| `Key_Is_Pressed()`                                | 无                        | uint8_t | 读取按键状态 (0=松开/1=按下)            |

#### 3.4.2 BSP/encoder.c/h -- JGB37-520 霍尔编码器

**引脚映射**:

| 编码器         | A 相 (脉冲中断) | B相 (方向检测, 只读) |
| -------------- | --------------- | -------------------- |
| 左轮 (Motor A) | PA25 (双边沿)   | PA31                 |
| 右轮 (Motor B) | PA26 (双边沿)   | PA28                 |

**物理参数**:

| 参数宏                     | 默认值 | 说明                                       |
| -------------------------- | ------ | ------------------------------------------ |
| `WHEEL_DIAMETER_MM`      | 68.0   | 轮胎直径 (mm)                              |
| `WHEEL_CIRCUMFERENCE_MM` | 213.63 | 轮胎周长 (mm), π x 68                     |
| `ENCODER_PPR`            | 414    | 双边沿每转脉冲 (11PPR x 18.8减速比 x 2 边沿) |
| `ENCODER_MM_PER_PULSE`   | 0.517  | 每个脉冲对应的毫米数 (标定值)              |
| `TRACK_WIDTH_MM`         | 220.0  | 左右轮中心间距 (mm, 用户实测)              |

**PPR 计算说明**: JGB37-520 编码器电机轴 11PPR, 减速比 1:18.8, 输出轴 207PPR。双边沿计数后 (上升沿+下降沿都计数), 有效 PPR 变为 207 x 2 = 414 PPR。

**`Encoder_Data` 结构体**:

| 字段             | 类型                 | 说明           |
| ---------------- | -------------------- | -------------- |
| `pulse_count`  | `volatile int32_t` | 当前脉冲累计值 |
| `last_count`   | `int32_t`          | 上次计数值快照 |
| `delta_pulses` | `int32_t`          | 本次增量脉冲   |
| `speed_mm_s`   | `float`            | 速度 (mm/s)    |
| `distance_mm`  | `float`            | 累计距离 (mm)  |

**API 函数**:

| 函数                           | 入参          | 返回值  | 说明             |
| ------------------------------ | ------------- | ------- | ---------------- |
| `Encoder_Init()`             | 无            | void    | 清零软件状态     |
| `Encoder_UpdateSpeed(dt_ms)` | 时间间隔 (ms) | void    | 计算速度和距离   |
| `Encoder_GetPulsesA()`       | 无            | int32_t | 左轮脉冲累计值   |
| `Encoder_GetPulsesB()`       | 无            | int32_t | 右轮脉冲累计值   |
| `Encoder_PulsesToMM(pulses)` | 脉冲数        | float   | 脉冲 → 毫米转换 |
| `Encoder_MMToPulses(mm)`     | 毫米数        | int32_t | 毫米 → 脉冲转换 |

**注意**: GPIO 和中断配置在 `ti_msp_dl_config.c` 中, ISR 在 `main.c` 中, 本文件仅负责软件状态和数据转换。

#### 3.4.3 BSP/grayscale.c/h -- 八路灰度传感器

**硬件连接**:

- 3-bit MUX 地址选择: AD0=PA14 (LSB), AD1=PA15, AD2=PA16 (MSB)
- 输出信号: OUT=PA17, 传感器 OUT=LOW (白/反射) 取反后返回 1=白, OUT=HIGH (黑/吸收) 取反后返回 0=黑

**通道建立时间**: >= 50us, 8 通道完整读取时间 = 8 x 50us = 400us。

**线位置算法** (加权平均法):

```
权值表: [-8, -5, -2, -1, +1, +2, +5, +8]  (左4通道负权, 右4通道正权)

position = Σ(weight[i]) / count_black  (仅对黑色通道求和)
```

输出范围: -100 (极左) ~ 0 (正中) ~ +100 (极右)

**滑动窗口滤波**: 4 样本移动平均, 平滑线位置抖动。

**`GrayscaleData` 结构体**:

| 字段                  | 类型         | 说明                     |
| --------------------- | ------------ | ------------------------ |
| `raw_position`      | `int16_t`  | 原始线位置 (-100~+100)   |
| `filtered_position` | `int16_t`  | 滤波后线位置             |
| `channel_values[8]` | `uint16_t` | 8 通道原始值 (1=白/0=黑) |
| `line_detected`     | `uint8_t`  | 至少 1 个通道为黑        |
| `line_count`        | `uint8_t`  | 检测到黑线的通道数       |

**API 函数**:

| 函数                                 | 入参                       | 返回值   | 说明                        |
| ------------------------------------ | -------------------------- | -------- | --------------------------- |
| `Grayscale_Init()`                 | 无                         | void     | 初始化滤波窗口              |
| `Grayscale_ReadAll(values)`        | [out] 8元素数组            | void     | 读取全部 8 通道             |
| `Grayscale_ReadChannel(ch)`        | 通道号 (0-7)               | uint16_t | 读单个通道                  |
| `Grayscale_CalcPosition(values)`   | 8元素数组                  | int16_t  | 算线位置                    |
| `Grayscale_Update(data)`           | [out] 结果结构体           | void     | 读+算+滤波, 一次完成        |
| `Grayscale_Visualize(values, buf)` | 8元素数组 + [out] 9字节buf | void     | 生成可视化字符串 "#_#___##" |

#### 3.4.4 BSP/mpu6050.c/h -- MPU6050 陀螺仪

**配置**: I2C0 (PA10 SDA / PA11 SCL), 地址 0x68, DMP @200Hz, INT 下降沿 PA27

**初始化流程**:

1. `MPU6050_initialize()`: 读 WHO_AM_I 验证 → 设置时钟源 Y Gyro PLL → 陀螺仪量程 ±2000dps → 加速度计量程 ±2g → 退出睡眠
2. `DMP_Init()`: 加载 DMP 固件 → 设置传感器组合 → 配置 FIFO → 设置采样率 → 设置方向矩阵 → 使能 DMP 特性 (6轴四元数/姿态角/原始加速度/校准陀螺仪) → 自检 → 使能 DMP
3. 如果任何步骤失败 → `mpu6050_ready = 0` (不重启MCU, 继续运行但无陀螺仪数据)

**Read_DMP()**: 读取 DMP FIFO, 解算四元数 → 转欧拉角 (Yaw/Pitch/Roll)

**全局变量**:

| 变量                           | 类型                 | 说明                   |
| ------------------------------ | -------------------- | ---------------------- |
| `mpu6050_ready`              | `volatile uint8_t` | DMP 初始化成功标志     |
| `Yaw` / `Pitch` / `Roll` | `float`            | 欧拉角 (度)            |
| `gyro[3]`                    | `short`            | DMP 校准后角速度 (LSB) |
| `accel[3]`                   | `short`            | DMP 原始加速度 (LSB)   |

**API 函数**:

| 函数                         | 入参 | 返回值  | 说明                            |
| ---------------------------- | ---- | ------- | ------------------------------- |
| `MPU6050_initialize()`     | 无   | void    | 基础初始化 (时钟+量程+唤醒)     |
| `MPU6050_testConnection()` | 无   | uint8_t | 检测 WHO_AM_I == 0x68           |
| `MPU6050_getDeviceID()`    | 无   | uint8_t | 读设备 ID 寄存器                |
| `DMP_Init()`               | 无   | void    | DMP 固件加载与初始化            |
| `Read_DMP()`               | 无   | void    | 读 DMP 姿态数据 (在 ISR 中调用) |
| `Read_Temperature()`       | 无   | int     | 读温度传感器 (摄氏度 x10)       |

#### 3.4.5 BSP/key.c/h -- 按键驱动

**硬件**: PB21, 按键接 GND, 内部上拉, 按下=低电平 (代码中取反, 按下=1)。

**消抖策略**:

- 电平跳变时记录跳变时刻, 冻结状态机
- 稳定 40ms 后状态机恢复运作
- 使用 `stable_time` 记录当前电平的稳定起始时间

**事件检测阈值**:

| 宏                         | 值 (ms) | 含义                            |
| -------------------------- | ------- | ------------------------------- |
| `KEY_DEBOUNCE_MS`        | 40      | 消抖稳定时间                    |
| `KEY_SHORT_MAX_MS`       | 500     | 短按最大持续时间                |
| `KEY_LONG_MIN_MS`        | 500     | 长按最小持续时间                |
| `KEY_LONG_MAX_MS`        | 5000    | 长按最大持续时间 (>5000=超长按) |
| `KEY_VERYLONG_MIN_MS`    | 5000    | 超长按最小持续时间              |
| `KEY_DOUBLE_INTERVAL_MS` | 400     | 双击最大间隔                    |

**`KeyEvent` 枚举**:

| 事件                   | 值 | 说明                       |
| ---------------------- | -- | -------------------------- |
| `KEY_EVENT_NONE`     | 0  | 无事件                     |
| `KEY_EVENT_SHORT`    | 1  | 短按 (<500ms)              |
| `KEY_EVENT_LONG`     | 2  | 长按 (500ms~5s)            |
| `KEY_EVENT_DOUBLE`   | 3  | 双击 (两次短按间隔 <400ms) |
| `KEY_EVENT_VERYLONG` | 4  | 超长按 (>5s)               |

**双击检测**: 第一次短按不立即返回, 而是 `double_armed = 1` 并记录释放时间; 如果在 400ms 内检测到第二次短按则返回 DOUBLE; 如果超时则返回 SHORT (确认单次短按)。

**API 函数**:

| 函数                         | 入参                | 返回值       | 说明                |
| ---------------------------- | ------------------- | ------------ | ------------------- |
| `Key_Init(ks)`             | 状态结构体指针      | void         | 初始化按键状态      |
| `Key_Scan(ks, current_ms)` | 状态指针 + 当前时间 | `KeyEvent` | 按键扫描状态机      |
| `Key_IsPressed()`          | 无                  | uint8_t      | 读当前电平 (已消抖) |

#### 3.4.6 BSP/lcd_st7735s.c/h -- ST7735S LCD 驱动

**配置**: SPI1 (PB8 MOSI / PB9 SCK), Motorola 3线模式0, 8MHz, 128x160 分辨率, RGB565。

**控制引脚**: RES=PB10 (低复位), DC=PB11 (高=数据/低=命令), CS=PB14 (低选中), BLK=PB26 (高=背光亮)。

**内嵌字库**: 8x16 点阵 ASCII, 95 个可打印字符 (0x20~0x7E), 1520 字节存储在 Flash 中。

**API 函数**:

| 函数                                     | 入参                 | 返回值 | 说明                                |
| ---------------------------------------- | -------------------- | ------ | ----------------------------------- |
| `LCD_GPIO_Init()`                      | 无                   | void   | GPIO 初始化                         |
| `LCD_SPI_Init()`                       | 无                   | void   | SPI1 初始化                         |
| `LCD_Init()`                           | 无                   | void   | 完整初始化 (GPIO+SPI+命令序列+清屏) |
| `LCD_Clear(color)`                     | 16位 RGB565 颜色     | void   | 全屏填充                            |
| `LCD_DrawPixel(x, y, color)`           | 坐标 + 颜色          | void   | 绘单个像素点                        |
| `LCD_Fill(x, y, w, h, color)`          | 矩形区域 + 颜色      | void   | 填充矩形                            |
| `LCD_ShowChar(x, y, ch, color, bg)`    | 坐标 + 字符 + 颜色   | void   | 显示 1 个 ASCII 字符                |
| `LCD_ShowString(x, y, str, color, bg)` | 坐标 + 字符串 + 颜色 | void   | 显示字符串 (支持\\n 换行)           |
| `LCD_SetRotation(rot)`                 | 旋转角度             | void   | 设置显示旋转 (预留, 当前空)         |

#### 3.4.7 BSP/delay.c/h -- 精确延时

**原理**: 轮询 SysTick 24位向下计数器 (CPUCLK = 80MHz)。

**`delay_us(__us)`**: 计算目标计数 = __us x 80 (ticks/us), 然后轮询 SysTick->VAL 累加消耗计数直到达标。入口补偿 tcnt=38 用于抵消函数调用开销。

**`delay_ms(ms)`**: 调用 delay_us(ms x 1000)。

**延时范围**: 受 24位计数器和累积方式限制, 最大约 16 秒。

---

### 3.5 系统配置

#### 3.5.1 empty.syscfg -- SysConfig 配置入口

SysConfig 图形化配置工具的工程文件, 定义了所有外设和引脚的配置:

- **时钟树**: SYSOSC(32MHz) → PLL(x5) → /2 = 80MHz MCLK
- **GPIO**: LEDB(PB22), MPU6050 INT(PA27, 下降沿)
- **I2C0**: PA10(SDA) / PA11(SCL), 400kHz Fast Mode
- **UART0**: 调试串口, 115200 baud (与 I2C 共享 PA10/PA11, 通过 Jumper 选择)
- **SysTick**: 80MHz / 80000 = 1ms 周期
- **TIMA0**: PWM 电机输出, BUSCLK/8=4MHz, 周期=1000, 频率=4kHz

**注意**: Keil 预编译步骤 (BeforeMake) 已被禁用, `.syscfg` 修改不会自动覆盖 `ti_msp_dl_config.c/h`。需要手动运行 `syscfg_wrapper.bat` 重新生成。

#### 3.5.2 ti_msp_dl_config.c/h -- SysConfig 自动生成代码

由 SysConfig 工具自动生成, 禁止手动修改。包含:

- `SYSCFG_DL_init()`: 总初始化函数, 内部顺序调用各模块初始化
- `SYSCFG_DL_initPower()`: 电源配置
- `SYSCFG_DL_SYSCTL_init()`: 系统控制 (时钟树配置)
- `SYSCFG_DL_GPIO_init()`: GPIO 引脚和中断配置
- `SYSCFG_DL_I2C_0_init()`: I2C0 配置 (400kHz)
- `SYSCFG_DL_SYSTICK_init()`: SysTick 配置 (1ms)
- `SYSCFG_DL_PWM_MOTOR_init()`: TIMA0 PWM 配置

#### 3.5.3 keil/ -- Keil 工程文件

| 文件                                        | 说明                                                    |
| ------------------------------------------- | ------------------------------------------------------- |
| `empty_LP_MSPM0G3507_nortos_keil.uvprojx` | Keil 工程文件 (含编译选项、文件组、include path)        |
| `empty_LP_MSPM0G3507_nortos_keil.uvoptx`  | Keil 选项文件 (调试器设置、窗口布局等本地配置)          |
| `mspm0g3507.sct`                          | 分散加载脚本 (内存布局: ROM=0x00000000, RAM=0x20000000) |

---

## 4. 参数速查表

### 4.1 编码器/物理参数 (encoder.h)

| 参数                     | 默认值 | 可调范围  | 文件      | 调大/调小影响                          |
| ------------------------ | ------ | --------- | --------- | -------------------------------------- |
| `WHEEL_DIAMETER_MM`    | 48.0   | 40~55     | encoder.h | 调大会使距离/速度计算偏大              |
| `ENCODER_PPR`          | 414    | 300~550   | encoder.h | 调大=计算精度更高 (需匹配硬件计数方式) |
| `ENCODER_MM_PER_PULSE` | 0.517  | 0.45~0.60 | encoder.h | 调大=每个脉冲对应更长的距离 (标定参数) |
| `TRACK_WIDTH_MM`       | 220.0  | 200~240   | encoder.h | 调大=航向纠正变弱; 调小=纠正变强       |

### 4.2 速度 PID 参数 (speed_controller.h)

| 参数                     | 默认值   | 可调范围 | 调大影响                   | 调小影响            |
| ------------------------ | -------- | -------- | -------------------------- | ------------------- |
| `SPEED_KP`             | 16.0     | 5~40     | 响应更快, 可能超调震荡     | 响应更慢, 更平滑    |
| `SPEED_KI`             | 2.0      | 0~10     | 更快消除稳态误差, 可能震荡 | 稳态误差消除慢      |
| `SPEED_KD`             | 0.0      | 0~5      | 抑制超调 (当前未使用)      | --                  |
| `SPEED_DEADBAND`       | 0.5 cm/s | 0~5      | 更大死区, 小偏差不调节     | 更敏感, 可能抖动    |
| `SPEED_OUTPUT_MAX`     | 550      | 200~800  | PID 可输出更大的 PWM 增量  | 限制 PID 最大修正   |
| `SPEED_EMA_ALPHA`      | 0.4      | 0.1~0.8  | 滤波响应更快 (更接近原始)  | 滤波更平滑 (但滞后) |
| `SPEED_PWM_SLEW_LIMIT` | 200      | 50~500   | PWM 变化更快               | PWM 变化更平缓      |
| `SPEED_SEP_THRESHOLD`  | 20 cm/s  | 10~40    | 积分分离更晚触发           | 更早禁用积分        |

### 4.3 转向 PID 参数 (steer_controller.h)

| 参数                 | 默认值   | 可调范围 | 调大影响               | 调小影响             |
| -------------------- | -------- | -------- | ---------------------- | -------------------- |
| `STEER_KP`         | 2.5      | 1~10     | 纠偏更强, 可能蛇形摆动 | 纠偏更弱, 可能跑离线 |
| `STEER_KI`         | 0.1      | 0~0.5    | 消除稳态偏移更有效     | 稳态偏移更大         |
| `STEER_KD`         | 0.5      | 0~2      | 抑制摆动, 但噪声更大   | 摆动抑制更弱         |
| `STEER_DEADBAND`   | 1.0      | 0.5~5    | 更大死区, 小偏移不纠   | 更敏感               |
| `STEER_OUTPUT_MAX` | 300 mm/s | 100~500  | 最大差速更大           | 最大差速更小         |

### 4.4 航向 PID 参数 (heading_controller.h, 备用)

| 参数           | 默认值 | 可调范围 | 调大影响     | 调小影响 |
| -------------- | ------ | -------- | ------------ | -------- |
| `HEADING_KP` | 6.0    | 2~15     | 航向纠正更强 | 纠正更弱 |
| `HEADING_KI` | 0.05   | 0~0.2    | 消除偏航漂移 | 漂移更大 |
| `HEADING_KD` | 0.3    | 0~1      | 抑制超调     | 可能过冲 |

### 4.5 M1 直线行驶参数 (mode_straight.c)

| 参数                           | 默认值    | 可调范围 | 调大影响                 | 调小影响         |
| ------------------------------ | --------- | -------- | ------------------------ | ---------------- |
| `STRAIGHT_TARGET_DIST_CM`    | 200       | 10~500   | 行驶更远                 | 行驶更近         |
| `STRAIGHT_TARGET_SPEED_CM_S` | 60        | 10~100   | 车速更快                 | 车速更慢         |
| `STRAIGHT_TIMEOUT_S`         | 15        | 5~60     | 更宽松的超时             | 更严格的超时     |
| `STRAIGHT_STALL_MS`          | 500       | 200~2000 | 堵转检测更宽松           | 堵转检测更灵敏   |
| `PWM_OFFSET`                 | 120       | 50~200   | 所有速度段 PWM 整体提高  | 整体降低         |
| `PWM_SLOPE`                  | 9.1       | 5~15     | 高速需要更多 PWM         | 高速需要更少 PWM |
| `ENC_HEADING_KP`             | 0.2       | 0.05~0.5 | 航向纠正更强             | 纠正更弱         |
| `ENC_HEADING_DEADZONE_DEG_S` | 3.0       | 1~10     | 死区更大                 | 死区更小         |
| `ENC_HEADING_MAX_CORRECTION` | 10.0 cm/s | 5~30     | 单轮最大速度差更大       | 最大差更小       |
| `PWM_BALANCE_L_MINUS_R`      | 0         | -50~+50  | 正值=减左轮 (左轮偏强时) | 负值=减右轮      |
| `DECEL_CM_S2`                | 25        | 10~50    | 减速更平缓               | 减速更急         |
| `MIN_SPEED_END_CM_S`         | 12        | 5~20     | 终点速度更高             | 终点速度更低     |

### 4.6 M2 巡线参数 (mode_line_track.c)

| 参数                      | 默认值 | 可调范围 | 调大影响       | 调小影响          |
| ------------------------- | ------ | -------- | -------------- | ----------------- |
| `TRACE_FAST_SPEED_CM_S` | 30     | 15~50    | 直道更快       | 直道更慢          |
| `TRACE_SLOW_SPEED_CM_S` | 18     | 10~25    | 弯道更快       | 弯道更慢          |
| `TRACE_TURN_SPEED_CM_S` | 20     | 10~30    | 原地旋转更快   | 旋转更慢 (更精确) |
| `CORNER_LOST_MS`        | 120    | 80~200   | 更难判定直角弯 | 更易误判          |
| `CORNER_TARGET_DEG`     | 82     | 75~90    | 旋转角度更大   | 旋转角度更小      |
| `CORNER_FWD_MS`         | 80     | 40~150   | 直行过弯心更远 | 直行过弯心更少    |
| `TRACE_TIMEOUT_S`       | 60     | 10~120   | 更宽松的超时   | 更严格            |

### 4.7 电机参数 (motor.h)

| 参数                      | 默认值 | 可调范围 | 调大影响                 | 调小影响 |
| ------------------------- | ------ | -------- | ------------------------ | -------- |
| `PWM_MAX`               | 999    | (固定)   | --                       | --       |
| `MOTOR_B_STARTUP_BOOST` | 18     | 0~50     | 右轮启动补偿更强         | 补偿更弱 |
| `STARTUP_BOOST_CYCLES`  | 3      | 1~10     | 补偿持续时间更长 (x10ms) | 补偿更短 |

---

## 5. 中断向量分配

| 中断源         | 中断向量               | 优先级 | 触发条件                       | 频率                           | 处理函数                |
| -------------- | ---------------------- | ------ | ------------------------------ | ------------------------------ | ----------------------- |
| SysTick        | SysTick_IRQn           | 默认   | 定时器溢出 (80MHz/80000)       | 1000Hz                         | `SysTick_Handler()`   |
| GPIOA (GROUP1) | GPIOA_INT_IRQn         | 高     | PA25/PA26 双边沿 + PA27 下降沿 | 编码器可达数kHz, MPU6050 200Hz | `GROUP1_IRQHandler()` |
| TIMA0          | (硬件 PWM, 无软件中断) | --     | 硬件自动产生 PWM 波            | 4kHz                           | --                      |
| I2C0           | I2C0_INT_IRQn          | 默认   | I2C 传输完成/错误              | 与 DMP 库配合                  | `I2C0_IRQHandler()`   |

**中断优先级设计**:

- GPIOA GROUP1 优先级设为最高, 因为编码器双边沿中断频率可达数 kHz, 脉冲不可丢失
- GROUP1_IRQHandler 中编码器处理 (脉冲+1+清标志) 放 MPU6050 的 `Read_DMP()` 前面, 缩短编码器中断窗口
- M1 模式期间主动关闭 MPU6050 中断 (`DL_GPIO_disableInterrupt`), 消除 I2C 与编码器中断竞争

**中断共享说明**:

- PA25 (左编码器 A相), PA26 (右编码器 A相), PA27 (MPU6050 INT) 都挂在 GPIOA 上, 共用一个 GROUP1 中断向量
- ISR 通过 `DL_GPIO_getEnabledInterruptStatus()` 读取并判断具体是哪个引脚触发

---

## 6. 数据流图

### 6.1 传感器到全局缓存

```
[硬件]                    [ISR / 轮询]                [全局缓存]
编码器A (PA25边沿)  -->  GROUP1_IRQHandler  -->  g_enc_left_pulses
编码器B (PA26边沿)  -->  GROUP1_IRQHandler  -->  g_enc_right_pulses
MPU6050 DMP INT     -->  GROUP1_IRQHandler  -->  Read_DMP() → g_yaw/pitch/roll
灰度传感器 (PA14-17)-->  Sensor_Update()    -->  Grayscale_Update() → g_gs_*
```

### 6.2 主循环到模式层

```
main() 主循环 (每 10ms):
  1. g_enc_left_pulses  --(原子快照)-->  g_enc_left_delta  (同时清零 pulses)
  2. g_enc_right_pulses --(原子快照)-->  g_enc_right_delta (同时清零 pulses)
  3. Key_Scan() → KeyEvent
  4. ModeMgr_HandleKey(event)
  5. mode_if->update(dt=0.01)  ──克──>  模式内部:
       ├── 读取 g_enc_left_delta / g_enc_right_delta
       ├── 读取 g_gs_position / g_gs_line_detected
       ├── 读取 g_yaw / g_pitch / g_roll
       ├── 调用 Control 层控制器 (Speed/Steer/Heading)
       └── 输出 g_pwm_left / g_pwm_right → Motor_Set_Speed()
```

### 6.3 M1 直线行驶数据流

```
g_enc_left_delta ──克──> Speed_UpdateEncoders() ──> 左轮累计距离+速度
g_enc_right_delta ──克──> Speed_UpdateEncoders() ──> 右轮累计距离+速度
                              |
                              v
              左右轮速度差 → 角速率 = (vR-vL)/轮距
                              |
                              v
                  ENC_HEADING_KP × 角速率 = correction
                              |
              终点减速计算 → base_speed
                              |
    left_target  = base_speed + correction
    right_target = base_speed - correction
                              |
                 Speed_SetDifferential()
                              |
                    Speed_ControlUpdate()
                    (左右轮独立速度 PID)
                              |
              pwm_a = left.base_pwm + left.pid_correction
              pwm_b = right.base_pwm + right.pid_correction
                              |
              Motor_Set_Speed(pwm_a, pwm_b, FWD, FWD)
```

### 6.4 M2 巡线数据流

```
g_gs_position ──克──> Steer_Compute() ──> steer_diff (mm/s 速度差)
g_gs_line_detected 判断状态机:
  |
  ├─ FOLLOW: steer_diff → 左右轮目标速度 = base_speed ± steer_diff/20
  |  丢线>120ms → STATE_FWD
  |
  ├─ FWD: 直行慢速 80ms → STATE_TURN
  |
  └─ TURN: 左右轮反向旋转, 编码器算角, 累计>82度 → STATE_FOLLOW
                              |
                 Speed_SetDifferential()
                              |
                    Speed_ControlUpdate()
                              |
                    Motor_Set_Speed()
```

### 6.5 电机控制数据流

```
Motor_Set_Speed(speed_a, speed_b, dir_a, dir_b):
  1. 速度钳位到 [0, PWM_MAX=999]
  2. STBY=1 (使能 TB6612)
  3. Motor A: 设置 IN1/IN2 方向 → 写 PWM 比较值到 TIMA0 CCP0 (PA8)
  4. Motor B: 设置 BIN1/BIN2 方向 (已反转适配) → 右轮启动补偿 → 写 PWM 到 CCP1 (PA9)
  5. 两轮都停时 STBY=0 (待机省电)
                              |
                              v
      TIMA0 硬件自动输出 4kHz PWM 方波 → TB6612FNG H 桥 → JGB37-520 电机转动
```

---

> **文档结束**。本文件由 Claude Code 基于项目全部源文件自动生成。
> 如发现与代码不一致之处, 请以实际代码为准并同步更新本文档。
