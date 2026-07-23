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
7. **改完文件必须调** `scripts/auto_checkpoint.ps1`（详见 §💾 / 规则 §13）。

---

## 🟢 白名单速查（直接做）

- 读文件、查代码、查 SDK 例程（`D:\ti\mspm0_sdk_2_02_00_05\examples\`）
- 新建 / 改 `BSP/`、`Module/` 下的 `.c` / `.h` / `.syscfg`
- 改 Keil 工程里的 include path / 宏定义 / 文件路径
- 跑 `syscfg_wrapper.bat` 重新生成 `ti_msp_dl_config`
- Keil **编译**（Build / Rebuild），不烧录
- **改完文件后调** `scripts/auto_checkpoint.ps1 -Intent "..."`（详见 §💾）

---

## 🔴 黑名单速查（必须先问）

- 删任何文件 / 文件夹
- 改 SDK / Keil / SysConfig 路径
- 改启动文件 / 链接脚本
- 烧录（Flash Download / DAPLink 写 flash）
- 改 Windows 环境 / 全局配置
- 跨项目改 `moban_test` 等其他目录
- **工作区不干净时** `git reset --hard`
- **修改模板工程** `D:\keiltiproject\new\empty`（**只允许 read/grep**，禁止任何 write/edit/delete）

---

## 📂 目录约定

```
empty.syscfg          ← SysConfig GUI 入口
ti_msp_dl_config.c/h  ← SysConfig 自动生成（别手改）
main.c / empty.c      ← 主循环（只做调度）
BSP/<模块>/           ← 板级支持（motor / encoder / mpu6050 / oled / lcd / grayscale）
Module/<业务>/        ← 业务逻辑（pid / motor_ctrl / motion / path_plan）
scripts/              ← Agent 工作流脚本（auto_checkpoint / restore_last）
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

---

## 🔄 Git 回退工作流（必读摘要）

> 📖 **详细 SOP 见** [`AGENT_BEHAVIOR_RULES.md`](./AGENT_BEHAVIOR_RULES.md) **§12**（含命令速查、对比表、Windows 编码坑）。
> **本节只是速查**，完整工作流必读 §12。

**为什么有这一节**：用户希望在 AI Agent 改坏代码时能 30 秒内一键恢复——这是基本信任底线。

**Agent 改代码前必做两步**：
1. `git status` 确认工作区 clean（或先 commit 当前状态留锚点）
2. 改完后 `git diff` 给用户看清楚再问"满意吗？"

**三种回退方式速查**（推荐默认 C）：

| 方式 | 命令 | 何时用 |
|---|---|---|
| **A 局部** | `git checkout -- <文件>` | 没 commit，只丢工作区改动 |
| **B 整体** | `git reset --hard HEAD~1` | commit 没价值，干净扔掉（reflog 30 天可救） |
| **C 反向** | `git revert HEAD` | **推荐默认** — 保留历史，新增强制 commit |

**救命命令**：`git reflog` → 找被 `reset` 删掉的 commit hash → `git reset --hard <hash>` 找回来。

**Windows 编码坑**：`git log` 中文乱码时执行 `[Console]::OutputEncoding = [System.Text.Encoding]::UTF8` 后重试；或直接看 Trae 源代码管理面板（GUI）。

---

## 💾 自动保存与一键回退（必读摘要）

> 📖 **详细 SOP 见** [`AGENT_BEHAVIOR_RULES.md`](./AGENT_BEHAVIOR_RULES.md) **§13**（含触发词表、硬规则、异常处理）。
> **本节只是速查**，完整工作流必读 §13。

**为什么有这一节**：用户希望**用自然语言就能回退**——说"恢复上一版"就自动回退，不需要记忆任何 git 命令。

### Agent 必做：改完文件立即 auto-checkpoint

每次改完文件（不论是 1 个还是多个），**必须**执行：
```bash
powershell -ExecutionPolicy Bypass -File scripts/auto_checkpoint.ps1 -Intent "<简述意图>"
```
- 会自动 `git add -A` + `commit -m "auto: <意图>"`
- commit message 格式：`auto: <意图>`（中文 ≤30 字，描述"做了什么"）
- 跳过条件：工作区已干净（脚本会提示"无需 checkpoint"）

### Agent 必识别：用户触发词 → 自动回退

| 用户说的话 | Agent 执行 |
|---|---|
| **"恢复上一版"** / "回退一版" / "撤销上次" / "undo" | `restore_last.ps1`（默认 N=1） |
| "恢复上上一版" / "再回退一版" | `restore_last.ps1 -N 2` |
| "恢复 3 版" / "回退到第 3 次改动之前" | `restore_last.ps1 -N 3` |
| "恢复所有 AI 改动" / "回到我自己改的状态" | `restore_last.ps1 -All` |
| 模糊"回退一下" | 先按 N=1 执行，再问"还要再回退吗？" |

**关键承诺**：用户说"恢复上一版"时**直接执行**，不要反问"您想回退到哪个 commit"。

### 硬规则

- ❌ 改完文件不调 `auto_checkpoint.ps1` = 违反 §3
- ❌ 用户说"恢复上一版"时反问 = 违背"自动"承诺
- ❌ 把 `auto:` 前缀用于用户手动 commit（这是 Agent 专属前缀）

### 救命

回退错了？30 天内可找回：
```bash
git reflog                    # 列出所有 HEAD 历史
git reset --hard <hash>       # 找回来
```
