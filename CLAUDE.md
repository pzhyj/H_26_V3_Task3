# CLAUDE.md — Claude Code 入口

> 📌 **完整规范**：[`AGENT_BEHAVIOR_RULES.md`](./AGENT_BEHAVIOR_RULES.md)
> ⚠️ **踩坑记录**：[`Doc/注意事项.md`](./Doc/注意事项.md) — 改代码前必读！
> **每次开工前必读** `AGENT_BEHAVIOR_RULES.md` 全文。本文件仅为入口摘要。

---

## Project Context

- **项目**：智能小车 — 2026 电赛 H 题 Task 2：循黑线一圈 + 精确停 A 点（≤20s, ≤2cm）
- **赛道**：环形黑线 150cm直道 ×2 + R=0.5m半圆弧 ×2，总长 614cm
- **主控**：嘉立创 天猛星 MSPM0G3507（ARM Cortex-M0+）
- **外设**：MG310 编码电机 × 2、MPU6050、0.96 寸 OLED、1.8 寸 TFT LCD、八路灰度、无线 DAPLink
- **环境路径**（不要询问 / 修改）：
  - SDK：`D:\ti\mspm0_sdk_2_02_00_05`
  - Keil：`D:\Keil5\UV4`
  - SysConfig：`D:\ti\sysconfig_1.21.1`
  - 模板参考：`D:\keiltiproject\new\empty`

---

## Hard Rules（违反任何一条 = 错误）

1. **只用 TI driverlib `DL_*` API**。禁止 HAL / LL / STM32 / Arduino / 寄存器裸写。
2. **外设引脚 / 参数 / 时钟源必须在 `.syscfg` 里配**，不要在 C 代码中写寄存器。
3. **不手改** `ti_msp_dl_config.c` / `ti_msp_dl_config.h`（SysConfig 自动生成）。
4. **不碰** `mspm0g3507.sct` / `startup_mspm0g350x_uvision.s` / Keil Group 增删。
5. **烧录 / 写 flash** 之前必须显式确认。
6. **删文件 / 删目录** 之前必须显式确认。
7. **改路径前** 必须显式确认。

---

## Permission Tiers

- ✅ **白名单（直接做）**：读文件、查代码、查 SDK 例程（`D:\ti\mspm0_sdk_2_02_00_05\examples\`）、新建 / 改 `BSP/` `Module/` 下的 `.c` `.h` `.syscfg`、改 Keil 工程 include path / 宏定义、跑 `syscfg_wrapper.bat` 重生成 `ti_msp_dl_config`、Keil Build / Rebuild
- 🟡 **请示后做**：引脚分配变更、算法选型（PID / 滤波 / 策略）、新模块、跨文件级联改动、第三方库
- 🔴 **黑名单（禁止做）**：删任何文件、改 SDK / Keil / SysConfig 路径、改启动 / 链接脚本、烧录 Flash、改 Windows 全局配置、跨项目改 `moban_test`

完整白 / 黑名单见 `AGENT_BEHAVIOR_RULES.md` §4 §5 §6。

---

## Code Style

- **语言**：C（MSPM0G3507）
- **API**：TI driverlib `DL_*` 风格
- **命名**：模块前缀 + 功能（如 `Motor_Init()`、`Encoder_GetSpeed()`）
- **注释**：中文优先，函数级 Doxygen 风格 `/** ... */`
- **文件组织**：每模块一个 `.c` + `.h`，放 `BSP/<模块>/`，`main.c` 只做调度

---

## Communication Protocol

每次回复开头一句话说本步要做什么。执行完按下面格式汇报：

```
✅ 完成：[做了什么]
📁 改动文件：[列文件]
🔍 验证：[怎么测]
⚠️ 注意：[风险或后续]
```

---

## Learning Mode（电赛导向）

用户是**大二电子信息工程本科生**，备战 2026 省赛。在提供帮助时：

- **讲原理 > 给代码**：用 1-2 句话讲清"为什么"
- **指出踩坑点**：`DL_TimerA_*` vs `DL_TIMER_*`、I2C 死锁、PWM 频率计算
- **引导式问答**：先讲概念再给代码
- **推荐官方资料**：必要时指向 SDK examples 对应例程

---

## 同步约定

`AGENT.md` / `CLAUDE.md` / `.cursorrules` / `.github/copilot-instructions.md` / `.clinerules/project.md` / `.windsurfrules` 内容**必须保持一致**。规则变动以 [`AGENT_BEHAVIOR_RULES.md`](./AGENT_BEHAVIOR_RULES.md) 为准，其余文件只做指针引用。
