# 硬件接线说明 (v3.0 Task3步进电机+K230重规划)

> 本文档记录 MSPM0G3507 天猛星 + TB6612FNG + JGB37-520 + MS42CG + K230 的 H 题整车接线。
> v3.0 重规划要点:
>   1. 舵机MG996R → 改用 MS42CG步进电机 + D36A驱动模块 (1D摆杆倾角控制)
>   2. ESP32-S3-CAM → 改用 亚博智能K230视觉模块 (UART2通信)
>   3. HC-05蓝牙 → 删除 (不再使用)
>   4. 蜂鸣器 → 删除 (不再使用)
>   5. 保留所有Task2硬件 (电机/编码器/灰度/MPU6050/LCD/按键/LED)

---

## 1. 引脚总表

| 功能 | 信号名 | MSPM0 引脚 | IOMUX | 外设配置 | 备注 |
|------|------|-----------|-------|---------|------|
| **左电机PWM** | PWMA | PA8 | PINCM19 | TIMA0 CCP0 | 10kHz, 0-999 |
| **右电机PWM** | PWMB | PA9 | PINCM20 | TIMA0 CCP1 | 10kHz, 0-999 |
| 左电机方向 | AIN1 | PB4 | PINCM17 | GPIO 推挽输出 | 1=正转 |
| 左电机方向 | AIN2 | PB5 | PINCM18 | GPIO 推挽输出 | 1=正转 |
| 右电机方向 | BIN1 | PB6 | PINCM23 | GPIO 推挽输出 | 1=正转 |
| 右电机方向 | BIN2 | PB7 | PINCM24 | GPIO 推挽输出 | 1=正转 |
| 电机使能 | STBY | PA12 | PINCM34 | GPIO 推挽输出 | 0=待机 |
| **左编码器 A** | ENC_LA | PA25 | PINCM55 | GPIO 双边沿中断 | A 相脉冲 |
| 左编码器 B | ENC_LA_DIR | PA31 | PINCM6 | GPIO 输入 | B 相(方向判断) |
| **右编码器 A** | ENC_RB | PA26 | PINCM59 | GPIO 双边沿中断 | A 相脉冲 |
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
| **步进STEP1** | STEP1 | PA29 | PINCM4 | GPIO输出+TIMG6 ISR | D36A STEP+ |
| 步进DIR1 | DIR1 | PB15 | PINCM32 | GPIO 推挽输出 | D36A DIR+ |
| 步进EN1 | EN1 | PB16 | PINCM33 | GPIO 推挽输出 | D36A EN+ (低使能) |
| 步进编码A | ENC_A | PA30 | PINCM5 | GPIO 双边沿中断 | MS42CG A相 |
| 步进编码B | ENC_B | PB0 | PINCM12 | GPIO 输入 | MS42CG B相 |
| **K230 UART RX** | UART2_RX | PA22 | PINCM44 | UART2 RX | 接 K230 TX |
| K230 UART TX | UART2_TX | PA21 | PINCM43 | UART2 TX | 接 K230 RX |
| **按键** | KEY | PB21 | PINCM49 | GPIO 上拉输入 | 按下=GND |
| **LED 指示** | LED | PB22 | PINCM50 | GPIO 推挽输出 | 低电平点亮 |
| **SWD调试** | SWDIO | PA19 | — | DEBUG | 接 DAPLink |
| SWD调试 | SWCLK | PA20 | — | DEBUG | 接 DAPLink |

---

## 2. 模块接线详图

### 2.1 TB6612FNG ↔ MSPM0 (电机驱动, 保持不变)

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

### 2.2 编码器 ↔ MSPM0 (JGB37-520, 保持不变)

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

### 2.3 MS42CG步进电机 + D36A驱动模块 ← MSPM0 (新增!)

```
D36A双路驱动模块          MSPM0G3507
┌──────────────────┐      ┌──────────────┐
│ STEP1+  ─────────────── PA29     │ GPIO输出 (TIMG6 ISR翻转)
│ DIR1+   ─────────────── PB15     │ GPIO输出 (方向)
│ EN1+    ─────────────── PB16     │ GPIO输出 (L=使能)
│ STEP1-  ────────┬──────── GND    │ 共地
│ DIR1-   ────────┤                 │
│ EN1-    ────────┘                 │
│                  │      ┌──────────────┐
│ VCC (9~36V) ─── 电池11V/12V         │ 电机功率电源
│ GND     ──────────────── GND        │ 共地
│                  │      └──────────────┘
│ A+(黑)  ─── MS42CG A相绕组
│ A-(绿)  ─── MS42CG A相绕组
│ B+(红)  ─── MS42CG B相绕组
│ B-(蓝)  ─── MS42CG B相绕组
└──────────────────┘

MS42CG编码器排线 (6针, 单端输出)    MSPM0G3507
  ┌─────┬─────┬─────┬─────┬─────┬─────┐
  │ GND │  Z  │ PWM │  B  │  A  │ VCC │
  └──┬──┴──┬──┴──┬──┴──┬──┴──┬──┴──┬──┘
     │     │     │     │     │     │
     GND  (空)  (空)   PB0   PA30   5V
     共地              方向   脉冲   供电

  详细连接:
    A   (Pin5) ──── PA30  GPIO输入+双边沿中断 (脉冲计数)
    B   (Pin4) ──── PB0   GPIO输入 (方向判断)
    Z   (Pin2) ──── (可选) 每圈1脉冲, 归零用, Task3暂不接
    PWM (Pin3) ──── (空)   绝对角度PWM输出, Task3不使用
    VCC (Pin6) ──── 5V     编码器供电
    GND (Pin1) ──── GND    共地
```

> **注意:** 
> - 这是单端输出编码器, 无需差分芯片, 可直接接MSPM0 GPIO。
> - A/B信号: 5V电平输出, MSPM0是3.3V输入。短距离通常兼容, 如果不稳定需加2kΩ+3.3kΩ分压。
> - Z信号: 每转1个索引脉冲, Task3用软件归零(`Stepper_SetZero`), 暂不使用。
> - PWM信号: 磁编码器绝对角度输出(占空比=角度/360°), Task3不使用。

> **注意:** D36A模块使用共阳极接法。STEP-/DIR-/EN- 并接到GND。
> 细分设置通过D36A上的DIP开关选择, 推荐16细分(3200步/圈)。
> 电流设置根据MS42CG额定电流(2.0A)调整DIP开关。

### 2.4 K230视觉模块 ↔ MSPM0 (UART2 @921600) (新增!)

```
亚博智能K230模块      MSPM0G3507
  TX (UART TX) ────────── PA22    UART2 RX (PINCM44)
  RX (UART RX) ────────── PA21    UART2 TX (PINCM43)
  GND          ────────── GND
  5V/3.3V      ────────── 板载电源 (根据K230供电要求)
```

> **注意:** K230模块需要独立供电, 功耗较高(约3~5W)。
> 建议从LM2596 5V输出独立供电, 不要从MSPM0板载3.3V取电。
> 通信协议: 921600波特率, 8N1, 每帧以'\n'结尾。
> 帧格式: "BALL:+xx.x,+yy.y\r\n" (xx.x=X位置mm, yy.y=Y偏移mm)

### 2.5 TFT LCD (ST7735S 1.8" SPI) (保持不变)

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

### 2.6 MPU6050陀螺仪 (I2C0) (保持不变)

```
MPU6050             MSPM0G3507
  SDA ──────────────── PA10    I2C0 SDA
  SCL ──────────────── PA11    I2C0 SCL
  INT ──────────────── PA27    GPIO下降沿中断
  VCC ──────────────── 3.3V
  GND ──────────────── GND
  AD0 ──────────────── GND     (I2C地址=0x68)
```

### 2.7 灰度 + 按键 + LED (保持不变)

```
八路灰度传感器    MSPM0G3507
  AD0       ──────── PA14
  AD1       ──────── PA15
  AD2       ──────── PA16
  OUT       ──────── PA17
  VCC       ──────── 3.3V
  GND       ──────── GND

按键 + LED
  KEY       ──────── PB21    (上拉, 按下接 GND)
  LED       ──────── PB22    (低电平点亮 LED)
```

---

## 3. 电源树 (v3.0)

```
    3S 锂电池 (11.1V~12.6V)
    │
    ├──→ TB6612FNG VM  (电机供电 12V, 直接电池)
    │
    ├──→ D36A VCC (步进电机供电 12V, 直接电池)
    │     └──→ MS42CG步进电机
    │
    ├──→ LM2596 降压模块 → 5V
    │     ├──→ 天猛星 Vin (MSPM0板载3.3V LDO)
    │     │     ├──→ TB6612 VCC (3.3V)
    │     │     ├──→ MPU6050 VCC (3.3V)
    │     │     ├──→ TFT LCD VCC (3.3V)
    │     │     ├──→ 灰度传感器 VCC (3.3V)
    │     │     ├──→ 编码器 VCC × 2 (3.3V)
    │     │     └──→ D36A逻辑电源 (3.3V, 可选)
    │     │
    │     └──→ K230视觉模块 (5V独立供电, 峰值电流大)
    │
    └──→ 所有模块 GND 共地
```

> **供电原则:**
> - 步进电机 + 直流电机驱动功率级 → 独立供电 (不经过 MCU)
> - K230视觉模块 → 5V独立供电 (功耗高, 约3~5W)
> - MCU + 传感器 + 逻辑器件 → 统一 3.3V
> - 所有 GND 必须共地 (否则信号参考电平不同, 通信失败)

---

## 4. 新增中断资源分配

| 中断源 | 引脚 | 触发方式 | 优先级 | 用途 |
|--------|------|---------|--------|------|
| TIMG6 | — | 定时器归零 | 3 | 步进电机STEP脉冲生成 |
| UART2 | PA22(RX) | RX FIFO阈值 | 4 | K230球位置数据接收 |
| 步进ENC_A | PA30 | 双边沿 | 1 (GROUP1) | MS42CG编码器脉冲计数 |

---

## 5. 与 v2.0 的变更对比

| 项目 | v2.0 (原Task2方案) | v3.0 (Task2+Task3方案) |
|------|-------------------|----------------------|
| 摆杆执行器 | MG996R舵机 (PA29 TIMG6) | MS42CG步进电机 (PA29 TIMG6 ISR) |
| 视觉模块 | ESP32-S3-CAM (UART2 PA21/22) | K230视觉模块 (UART2 PA21/22) |
| 蓝牙 | HC-05 (UART3 PA13/PB2) | 删除 |
| 蜂鸣器 | 有源蜂鸣器 (PA24) | 删除 |
| 步进DIR/EN | — | PB15/PB16 (新增) |
| 步进编码器 | — | PA30/PB0 (新增) |
| 控制算法 | 巡线PID | 巡线PID + 级联PID球平衡 |
| 新增模式 | — | M3: 静态控球 (Task3) |

---

## 6. 接线检查清单

- [ ] PA29 → D36A STEP1+ (步进脉冲)
- [ ] PB15 → D36A DIR1+ (方向)
- [ ] PB16 → D36A EN1+ (使能)
- [ ] D36A STEP1-/DIR1-/EN1- → GND (共阳接法)
- [ ] D36A VCC → 电池12V, GND → 共地
- [ ] MS42CG 4线 → D36A A+/A-/B+/B-
- [ ] MS42CG编码器 → PA30(A相), PB0(B相), VCC, GND
- [ ] K230 TX → PA22, K230 RX → PA21, GND → GND
- [ ] K230 5V供电 → LM2596 5V输出
- [ ] 所有模块GND共地
