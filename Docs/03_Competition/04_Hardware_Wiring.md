# 硬件接线说明 (v2.0 引脚重规划)

> 本文档记录 MSPM0G3507 天猛星 + TB6612FNG + JGB37-520 的 H 题整车接线。
> v2.0 引脚重规划要点:
>   1. LCD 改用 SPI1 (避免 SPI0 与 SWD 调试冲突)
>   2. 舵机改用 PA29 (TIMG6) (原 PB8 与 LCD MOSI 冲突)
>   3. ESP32 改用 UART2(PA21/PA22) (原 PA2/PA3 是 ROSC/LFXIN 晶振引脚)
>   4. 蜂鸣器改用 PA24 (原 PB22 改为 LED)
>   5. 新增 HC-05 蓝牙 UART3(PB2/PA13)

---

## 1. 引脚总表

| 功能 | 信号名 | MSPM0 引脚 | IOMUX | 外设配置 | 备注 |
|------|------|-----------|-------|---------|------|
| **左电机PWM** | PWMA | PA8 | PINCM19 | TIMA0 CCP0 | 4kHz, 0-999 |
| **右电机PWM** | PWMB | PA9 | PINCM20 | TIMA0 CCP1 | 4kHz, 0-999 |
| 左电机方向 | AIN1 | PB4 | PINCM17 | GPIO 推挽输出 | 1=正转 |
| 左电机方向 | AIN2 | PB5 | PINCM18 | GPIO 推挽输出 | 1=正转 |
| 右电机方向 | BIN1 | PB6 | PINCM23 | GPIO 推挽输出 | 1=正转 |
| 右电机方向 | BIN2 | PB7 | PINCM24 | GPIO 推挽输出 | 1=正转 |
| 电机使能 | STBY | PA12 | PINCM34 | GPIO 推挽输出 | 0=待机 |
| **左编码器 A** | ENC_LA | PA25 | PINCM51 | GPIO 双边沿中断 | A 相脉冲 |
| 左编码器 B | ENC_LA_DIR | PA31 | PINCM6 | GPIO 输入 | B 相(方向判断) |
| **右编码器 A** | ENC_RB | PA26 | PINCM52 | GPIO 双边沿中断 | A 相脉冲 |
| 右编码器 B | ENC_RB_DIR | PA28 | PINCM3 | GPIO 输入 | B 相(方向判断) |
| **灰度 AD0** | GRAY_AD0 | PA14 | PINCM36 | GPIO 推挽输出 | 通道选择 LSB |
| 灰度 AD1 | GRAY_AD1 | PA15 | PINCM37 | GPIO 推挽输出 | |
| 灰度 AD2 | GRAY_AD2 | PA16 | PINCM38 | GPIO 推挽输出 | 通道选择 MSB |
| 灰度 OUT | GRAY_OUT | PA17 | PINCM39 | GPIO 输入 | 传感器数据读取 |
| **MPU6050 SDA** | I2C0_SDA | PA10 | PINCM21 | I2C0 SDA | 开漏(外部上拉) |
| **MPU6050 SCL** | I2C0_SCL | PA11 | PINCM22 | I2C0 SCL | |
| MPU6050 INT | MPU_INT | PA27 | PINCM60 | GPIO 下降沿中断 | DMP 数据就绪 |
| **TFT LCD SDA** | LCD_MOSI | PB8 | PINCM25 | SPI1 PICO | 主机输出从机输入 |
| TFT LCD SCK | LCD_SCK | PB9 | PINCM26 | SPI1 SCK | |
| TFT LCD CS | LCD_CS | PB14 | PINCM31 | GPIO 推挽输出 | 片选 |
| TFT LCD DC | LCD_DC | PB11 | PINCM28 | GPIO 推挽输出 | H=数据 |
| TFT LCD RST | LCD_RST | PB10 | PINCM27 | GPIO 推挽输出 | 复位 |
| TFT LCD BLK | LCD_BLK | PB26 | PINCM57 | GPIO 推挽输出 | H=背光亮 |
| **舵机 PWM** | SERVO | PA29 | PINCM55 | TIMG6 CCP0 | 50Hz, 原 PB8 改用 |
| **ESP32 UART RX** | UART_RX | PA22 | PINCM44 | UART2 RX | 接 ESP32 TX |
| ESP32 UART TX | UART_TX | PA21 | PINCM43 | UART2 TX | 接 ESP32 RX |
| **蓝牙 UART RX** | BT_RX | PA13 | PINCM35 | UART3 RX | 接 HC-05 TX |
| 蓝牙 UART TX | BT_TX | PB2 | PINCM2 | UART3 TX | 接 HC-05 RX |
| **按键** | KEY | PB21 | PINCM49 | GPIO 上拉输入 | 按下=GND |
| **蜂鸣器** | BUZZER | PA24 | PINCM54 | GPIO 推挽输出 | 原 PB22 改用 |
| **LED 指示** | LED | PB22 | PINCM50 | GPIO 推挽输出 | 低电平点亮 |
| **SWD调试** | SWDIO | PA19 | — | DEBUG | 接 DAPLink |
| SWD调试 | SWCLK | PA20 | — | DEBUG | 接 DAPLink |

---

## 2. 模块接线详图

### 2.1 TB6612FNG ↔ MSPM0

```
TB6612FNG           MSPM0G3507
┌─────────────┐     ┌──────────────┐
│ PWMA  ────────── PA8        │ TIMA0 CCP0 (PWM)
│ AIN1  ────────── PB4        │ GPIO 输出
│ AIN2  ────────── PB5        │ GPIO 输出
│ PWMB  ────────── PA9        │ TIMA0 CCP1 (PWM)
│ BIN1  ────────── PB6        │ GPIO 输出
│ BIN2  ────────── PB7        │ GPIO 输出
│ STBY  ────────── PA12       │ GPIO 输出
│ VCC   ────────── 3.3V       │ 逻辑供电
│ VM    ────────── 7.4~12V    │ 电机供电 (电池直供)
│ GND   ────────── GND        │
└─────────────┘     └──────────────┘
```

### 2.2 编码器 ↔ MSPM0

```
JGB37-520 (左轮)   MSPM0G3507
  A相(黄)  ──────── PA25  GPIO 双边沿中断
  B相(白)  ──────── PA31  GPIO 输入
  VCC(红)  ──────── 3.3V
  GND(黑)  ──────── GND

JGB37-520 (右轮)   MSPM0G3507
  A相(黄)  ──────── PA26  GPIO 双边沿中断
  B相(白)  ──────── PA28  GPIO 输入
  VCC(红)  ──────── 3.3V
  GND(黑)  ──────── GND
```

### 2.3 ESP32-S3-CAM ↔ MSPM0 (UART2)

```
ESP32-S3-CAM         MSPM0G3507
  TX (GPIO1) ──────── PA22   UART2 RX
  RX (GPIO3) ──────── PA21   UART2 TX
  GND       ──────── GND
  5V        ──────── 5V (独立稳压)
```

> **注意**: 不要用 PA2/PA3 (UART0)。PA2=ROSC(100kΩ 下拉到 GND)，PA3=LFXIN(32.768kHz 晶振输入)。
> 这两个引脚被晶振占用，不可用作普通 UART。改用 UART2 (PA21/PA22)。

### 2.4 舵机 MG996R

```
舵机 MG996R           MSPM0G3507
  信号(白/黄) ──────── PA29   TIMG6 CCP0 (50Hz PWM)
  VCC  (红)   ──────── 6V     (独立稳压模块)
  GND  (棕/黑) ──────── GND
```

> **注意**: 原计划用 PB8 (TIMG6)，但 PB8 被 SPI1 LCD 的 MOSI 占用。改用 PA29 的 TIMG6。

### 2.5 TFT LCD (ST7735S 1.8" SPI) 与 SPI Flash 共用

```
ST7735S             MSPM0G3507
  SDA (MOSI) ──────── PB8    SPI1 MOSI
  SCK        ──────── PB9    SPI1 SCK
  CS         ──────── PB14   GPIO (片选)
  DC (A0)    ──────── PB11   GPIO (数据/命令)
  RST        ──────── PB10   GPIO (复位)
  BLK (LED)  ──────── PB26   GPIO (背光)
  VCC        ──────── 3.3V
  GND        ──────── GND
```

> SPI 的 PB8/PB9 与板载 SPI Flash 共用总线，通过不同 CS 引脚区分设备。
> 原计划用 PA18~PA23 (SPI0)，但 PA19=SWDIO、PA20=SWCLK 被调试器占用，SPI0 不可用。
> 因此改用 SPI1，注意与 Flash 的 CS 冲突。

### 2.6 HC-05 蓝牙模块

```
HC-05               MSPM0G3507
  TX         ──────── PA13   UART3 RX
  RX         ──────── PB2    UART3 TX
  VCC        ──────── 3.3V  (不要接 5V, 会烧模块)
  GND        ──────── GND
```

### 2.7 灰度 + 按键 + LED + 蜂鸣器

```
八路灰度传感器    MSPM0G3507
  AD0       ──────── PA14
  AD1       ──────── PA15
  AD2       ──────── PA16
  OUT       ──────── PA17
  VCC       ──────── 3.3V
  GND       ──────── GND

按键 + LED + 蜂鸣器
  KEY       ──────── PB21    (上拉, 按下接 GND)
  LED       ──────── PB22    (低电平点亮 LED, 高电平灭)
  BUZZER    ──────── PA24    (有源蜂鸣器, 原 PB22 改用)
```

---

## 3. 电源树

```
    3S 锂电池 (11.1V~12.6V)
    │
    ├──→ TB6612FNG VM  (电机供电 12V, 直接电池)
    │
    ├──→ 6V 稳压模块 → 舵机 MG996R VCC
    │
    ├──→ 5V 稳压模块 → ESP32-S3-CAM (独立供电, 峰值电流大)
    │
    └──→ MSPM0 板载 LDO (输出 3.3V)
         ├──→ TB6612FNG VCC (3.3V 逻辑供电)
         ├──→ MPU6050 VCC (3.3V)
         ├──→ TFT LCD VCC (3.3V)
         ├──→ 灰度传感器 VCC (3.3V)
         ├──→ HC-05 VCC (3.3V)
         └──→ 编码器 VCC × 2 (3.3V)
```

> **供电原则**:
> - 舵机 + 电机驱动功率级 → 独立供电 (不经过 MCU)
> - MCU + 传感器 + 逻辑器件 → 统一 3.3V
> - 所有 GND 必须共地 (否则信号参考电平不同, 通信失败)

---

## 4. SPI1 与 Flash 共用注意事项

- SPI1_PICO (PB8) 接板载 SPI Flash 的 W_MOSI
- SPI1_SCLK (PB9) 接板载 SPI Flash 的 W_CLK
- 板载 SPI Flash 的 CS = PB6 (需确认, 可能无需操作)
- LCD 与 Flash 共用 MOSI/SCK, 通过各自 CS 引脚区分:
  - 操作 LCD 前拉低 LCD_CS (PB14), 操作完拉高
  - Flash 的 CS 由硬件或 bootloader 管理, 应用层不碰

## 5. I2C 地址说明 (避免冲突)

```
器件(当前方案)              vs  器件(备选方案)
MPU6050 on PA10/PA11(I2C0)     vs  MPU6050 on PA0/PA1(I2C0)
PA10/PA11 用作 I2C              vs  PA10/PA11 用作 UART0 USB 转串口
UART0 未使用(ESP32用UART2)      vs  UART0 用作 USB 转串口(调试输出)
蓝牙 HC-05 用 UART3              vs  无蓝牙, USB/串口屏占用
```

> 以上方案在 SysConfig 中通过配置 I2C0 引脚映射实现，无需改硬件。
