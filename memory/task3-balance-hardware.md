---
name: task3-balance-hardware
description: H题Task3静态控球新增硬件配置：MS42CG步进电机、D36A驱动、K230视觉模块的引脚分配和接线
metadata:
  type: project
---

# H题Task3 静态控球 — 新增硬件配置

## 引脚分配 (v3.0, 2026-07-31)

### 步进电机 MS42CG + D36A驱动
- STEP1: PA29 (PINCM4) — GPIO输出, TIMG6 ISR翻转
- DIR1: PB15 (PINCM32) — GPIO输出, H=CW正转
- EN1: PB16 (PINCM33) — GPIO输出, L=使能
- D36A使用共阳极接法: STEP-/DIR-/EN- → GND

### 步进编码器 (MS42CG内置)
- ENC_A: PA30 (PINCM5) — GPIO双边沿中断
- ENC_B: PB0 (PINCM12) — GPIO输入方向判断

### K230视觉模块 (UART2)
- RX: PA22 (PINCM44) — UART2 RX, 接K230 TX
- TX: PA21 (PINCM43) — UART2 TX, 接K230 RX
- 波特率: 921600, 8N1
- 协议: "BALL:+xx.x,+yy.y\r\n" 或 "LOST\r\n"

### 定时器
- TIMG6: 步进STEP脉冲生成, 可变周期, 中断优先级3
- UART2: K230数据接收, RX FIFO中断, 优先级4

### 已删除的旧配置
- 舵机MG996R (原PA29 TIMG6 CCP0 50Hz)
- ESP32-S3-CAM UART2 (原PA21/PA22)
- HC-05蓝牙UART3 (原PA13/PB2)
- 蜂鸣器 (原PA24)

**Why:** 2026电赛H题Task3需要步进电机替代舵机实现更精确的摆杆倾角控制，K230替代ESP32实现更强的视觉检测能力。
**How to apply:** 所有新引脚定义在 ti_msp_dl_config.h 中，初始化在 ti_msp_dl_config.c 中。接线参考 Docs/03_Competition/04_Hardware_Wiring.md 和 05_Task3_Balance_Setup.md。
