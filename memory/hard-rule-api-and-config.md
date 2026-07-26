---
name: hard-rule-api-and-config
description: 代码API约束和外设配置硬性规则
metadata:
  type: reference
---

# API 与外设配置硬性规则

1. **只用 TI driverlib `DL_*` API**。禁止 HAL/LL/STM32/Arduino/寄存器裸写。
2. **外设引脚、参数、时钟源必须在 `.syscfg` 中配置**，不在 C 代码中写寄存器。
3. **禁止手改** `ti_msp_dl_config.c` / `ti_msp_dl_config.h`（SysConfig 自动生成）。
4. **禁止碰** `mspm0g3507.sct`（链接脚本）、`startup_mspm0g350x_uvision.s`（启动文件）。
5. **Keil Group 不增删**（可改 include path 和宏定义）。
6. **注释语言：中文优先**。函数级用 Doxygen `/** ... */`。

**Why:** MSPM0 生态依赖 SysConfig 工具链，手改配置会导致 SysConfig 下次生成时覆盖。

**How to apply:** 每次改外设前先改 `.syscfg`，再运行 `syscfg_wrapper.bat` 重新生成配置。
