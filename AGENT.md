# AGENT.md — 本项目 Agent 入口

> 📌 **完整规范请阅读** [`AGENT_BEHAVIOR_RULES.md`](./AGENT_BEHAVIOR_RULES.md)（本文件只是入口摘要）。
> **每次开工前**必须先打开并**完整阅读** `AGENT_BEHAVIOR_RULES.md`，本文件不等于完整规范。

---

## 🚦 一句话总则

**白名单内的操作直接做；不在白名单内的先停下来问用户；黑名单内的禁止做。**
详细列表见 `AGENT_BEHAVIOR_RULES.md` §4 / §5。

---

## 🧭 项目背景

- **项目**：智能小车（2024 电赛 H 题复现，备战 2026 省赛）
- **主控**：嘉立创 天猛星 **MSPM0G3507**（ARM Cortex-M0+）
- **外设**：MG310 编码电机 × 2、MPU6050、OLED、TFT LCD、八路灰度、DAPLink
- **路径**（**不要问、不要改**）：
  - SDK：`D:\ti\mspm0_sdk_2_02_00_05`
  - Keil：`D:\Keil5\UV4`
  - SysConfig：`D:\ti\sysconfig_1.21.1`
  - 模板参考：`D:\keiltiproject\moban_test`

---

## 🚨 硬性约束（违反任何一条 = 出错）

1. **只准用 TI driverlib `DL_*` API**。禁止 HAL / LL / STM32 / Arduino / 寄存器裸写。
2. **外设引脚 / 参数 / 时钟源一律在 `.syscfg` 里配**，不要在 C 代码里写。
3. **不要手改** `ti_msp_dl_config.c` / `ti_msp_dl_config.h`（SysConfig 自动生成）。
4. **不要碰** `mspm0g3507.sct` / `startup_mspm0g350x_uvision.s` / Keil Group 增删。
5. **烧录 / 写 flash** → 必须显式确认，**不要**自动触发。
6. **删文件**（`Remove-Item` / `rm`）→ 必须显式确认。

---

## 🟢 白名单速查（直接做）

- 读文件、查代码、查 SDK 例程（`D:\ti\mspm0_sdk_2_02_00_05\examples\`）
- 新建 / 改 `BSP/`、`Module/` 下的 `.c` / `.h` / `.syscfg`
- 改 Keil 工程里的 include path / 宏定义 / 文件路径
- 跑 `syscfg_wrapper.bat` 重新生成 `ti_msp_dl_config`
- Keil **编译**（Build / Rebuild），不烧录

---

## 🔴 黑名单速查（必须先问）

- 删任何文件 / 文件夹
- 改 SDK / Keil / SysConfig 路径
- 改启动文件 / 链接脚本
- 烧录（Flash Download / DAPLink 写 flash）
- 改 Windows 环境 / 全局配置
- 跨项目改 `moban_test` 等其他目录

---

## 📂 目录约定

```
empty.syscfg          ← SysConfig GUI 入口
ti_msp_dl_config.c/h  ← SysConfig 自动生成（别手改）
main.c                ← 主循环（只做调度）
BSP/<模块>/           ← 板级支持（motor / encoder / mpu6050 / oled / lcd / grayscale）
Module/<业务>/        ← 业务逻辑（pid / motor_ctrl / motion / path_plan）
keil/                 ← Keil 工程
```

详见 `AGENT_BEHAVIOR_RULES.md` §7。

---

## 🤖 Agent Stack 适配

| 入口文件 | 适用 Agent |
|---|---|
| `AGENT.md`（本文件） | Trae / 通用 IDE 内 Agent |
| `CLAUDE.md` | Claude Code |
| `.cursorrules` | Cursor |
| `.github/copilot-instructions.md` | GitHub Copilot |
| `.clinerules/project.md` | Cline |
| `.windsurfrules` | Windsurf |

**所有入口文件的共同约定**：
- 必读 `AGENT_BEHAVIOR_RULES.md`
- 不重复规则正文，只放指针 + 摘要
- 任何规则变动以 `AGENT_BEHAVIOR_RULES.md` 为准

---

## ✍️ 沟通约定

- **回复开头**一句话说本步要做什么
- **执行完**用以下格式汇报：
  ```
  ✅ 完成：[做了什么]
  📁 改动文件：[列文件]
  🔍 验证：[怎么测]
  ⚠️ 注意：[风险或后续]
  ```
- **电赛导向**：讲原理 > 给代码；指出踩坑点；推荐 SDK 例程
