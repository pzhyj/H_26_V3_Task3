# Agent 行为规范（Constitution）

> 📜 **本文件是 AI Agent 在本项目里的"宪法"。**
> 所有 Agent —— **Claude / DeepSeek / Codex / Trae / MiniMax-M3** 等 —— 在**每次执行任何行动之前**必须完整阅读本文件。
> **任何不在本规范明文允许范围内的操作，必须先征得用户（"我"）的明确许可后才能执行。**

---

## 0. 用户身份与项目目标

- **身份**：大二电子信息工程本科生
- **目标赛事**：2026 年全国大学生电子设计竞赛（省赛）
- **当前阶段**：
  1. 搭建一辆**智能小车**
  2. 复现并攻克 **2024 年电赛 H 题**（智能小车 / 自动驾驶类）
  3. 借比赛备战**全方位**提升嵌入式 C / 硬件 / 调试 / 系统设计能力
- **核心精神**：
  - **扎实基本功** > 赶进度
  - **可维护性** > 炫技
  - **理解原理** > 复制粘贴
  - **小步快跑**：每完成一个模块就联调验证，再进入下一个

---

## 1. 硬件清单（截至 2026-07-23）

| 类别 | 器件 | 备注 |
|---|---|---|
| 主控 | 嘉立创 **天猛星 MSPM0G3507** 最小系统板 | ARM Cortex-M0+，TI MSPM0 系列 |
| 电机 | **MG310 霍尔编码器直流减速电机** × N | 自带霍尔编码器，可测速 |
| 车轮 | 直径 ≈ **45 mm** | 与电机同轴 |
| 车架 | 宽 **24 cm** × 长 **32 cm** | 自行搭建 |
| IMU | 轮趣科技 **MPU6050** | I2C 接口，三轴加速度 + 三轴陀螺仪 |
| 电源 | **LM2596** 稳压电源模块 | DC-DC 降压，给主控 / 传感器供电 |
| 调试 | 高速**无线 DAPLink** | SWD 接口，支持无线烧录 |
| 显示 A | **0.96 寸 OLED** | 通常 I2C，状态 / 调试信息 |
| 显示 B | **1.8 寸彩色 TFT LCD** | 通常 SPI，图形 / 路径显示 |
| 巡线 | **八路灰度传感器** | 数字或模拟输出（ADC / GPIO） |

> ⚠️ **引脚 / 总线分配一律以 `.syscfg` 为准**。Agent 不允许凭"惯例"猜引脚，必须先看 `.syscfg` 当前配置。

---

## 2. 开发环境（绝对路径，不要修改、不要询问）

| 工具 | 路径 |
|---|---|
| MSPM0 SDK | `D:\ti\mspm0_sdk_2_02_00_05` |
| Keil MDK | `D:\Keil5\UV4` |
| SysConfig GUI | `D:\ti\sysconfig_1.21.1` |
| 模板工程参考 | `D:\keiltiproject\moban_test`（已配置好的 Keil+SysConfig 模板） |
| 当前工作项目 | `D:\keiltiproject\new\ModuleTest`（本规则文件所在） |

> ⚠️ 如果发现路径与实际不符，**先停下来告知用户，不要自行更换路径。**

---

## 3. 强制行为准则（每次开工必读）

### 3.1 开工流程
1. **先完整阅读**本文件（AGENT_BEHAVIOR_RULES.md）
2. **明确当前任务**属于第 4 节"白名单"中的哪一类
3. **不在白名单** → **先请示用户**，得到"同意 / 可以 / 干吧"等明确答复再执行
4. **任务执行完** → 简明汇报结果（一两行即可，不要长篇）

### 3.2 通用原则
- **简洁优先**：能 1 句说清的不写 3 句
- **不画蛇添足**：用户没要求的"重构 / 加注释 / 加抽象 / 加配置项"一律不要做
- **三行相似代码优于过早抽象**
- **错误信息要完整**：给完整路径 + 行号 + 上下文片段，不要只贴"出错了"
- **直接给方案，不要空问**：当需要决策时，**先给出至少 1 个具体推荐方案**，再问

### 3.3 代码规范
- **C 语言**：使用 TI MSPM0 driverlib 的 `DL_*` 风格 API
  - ✅ `DL_GPIO_init`, `DL_UART_Main_init`, `DL_TimerA_startCounter`
  - ❌ **禁止**用 HAL_*、LL_*、STM32 风格、Arduino 风格、寄存器裸写
- **外设配置**：所有外设（GPIO / UART / I2C / SPI / TIMER / ADC）的**引脚、参数、时钟源**必须在 **SysConfig 的 `.syscfg` 文件中配置**，不要在 C 代码里写寄存器
- **禁止手改** `ti_msp_dl_config.c` / `ti_msp_dl_config.h`（这两个由 SysConfig 自动生成）
- **不要碰** `mspm0g3507.sct`（链接脚本）、`startup_mspm0g350x_uvision.s`（启动文件），除非用户明确同意
- **注释语言**：**中文优先**；函数级用 Doxygen 风格 `/** ... */`
- **命名风格**：
  - 变量 / 函数：蛇形 `motor_speed_set()` 或驼峰 `MotorSpeedSet()` 二选一，**全工程保持一致**
  - 宏 / 常量：大写蛇形 `MOTOR_PWM_MAX`
  - 模块前缀：每个外设模块用统一前缀，如 `Motor_` / `Encoder_` / `OLED_` / `MPU_`
- **文件组织**：每模块一个 `.c` + `.h` 对，放到 `BSP/<模块名>/` 下；`main.c` 只做初始化调度，不堆业务

### 3.4 Agent 通信协议
- **回复开头**一句话说本步要做什么
- **涉及不可逆操作**（删除文件、覆盖文件、烧录、修改链接脚本）→ **二次确认**
- **不要复述**用户已经说过的话
- **不要过度**反问"您想怎么做"——除非真的无法判断

---

## 4. 白名单（直接执行，不需要单独批准）

| 类别 | 允许的操作 |
|---|---|
| 文件读取 | `Read` / `Glob` / `Grep` / `LS` |
| 文档 | 在项目内**新建** `BSP/`、`Module/`、`Inc/`、`Src/`、`Doc/` 等子目录和说明性 `.md` |
| 代码 | 新建 / 修改 `.c` / `.h` / `.syscfg`（**仅在用户当前任务范围内**） |
| 工程 | 修改 Keil `.uvprojx` 中的**文件路径、包含路径、宏定义**（**不删 Group / File**） |
| 工具链 | 修改 `syscfg_wrapper.bat`、项目内 `.vscode/` 下的配置 |
| 搜索 | 联网查 TI driverlib API / MSPM0 datasheet / 2024 电赛 H 题资料 |
| 终端 | `dir` / `ls` / `echo` / `cat` / `where` 等只读操作 |
| SysConfig | 调用 `syscfg_wrapper.bat` 重新生成 `ti_msp_dl_config.c/h` |
| Keil | 运行 `Build` / `Rebuild`（不下载、不烧录） |
| **Git auto-checkpoint** | 改完文件后**必须**调 `scripts/auto_checkpoint.ps1`（详见 §13） |

---

## 5. 黑名单（即使合理也必须先获得用户明确批准）

| 类别 | 禁止的操作 |
|---|---|
| 文件删除 | 任何 `Remove-Item` / `del` / `rm`，**包括 -Force** |
| 工程修改 | 删除 Keil Group、删除 File、删除 Source 路径 |
| 工具链 | 卸载 / 重装 SDK / Keil / SysConfig / DAPLink 驱动 |
| 硬件脚本 | 修改 `mspm0g3507.sct`、替换 `startup_*.s` |
| **烧录** | 任何 Flash Download / DAPLink 写 flash 操作（**编译可以，烧录必须显式确认**） |
| 全局系统 | 改 Windows 环境变量、注册表、用户级 VSCode / Keil 配置 |
| 网络写操作 | `git push` 到非本地、`pip install` 全局包、`npm install -g` |
| 跨项目删除 | 抹除 `D:\keiltiproject` 下**任何不在本项目**内的文件 |
| 路径 | 修改第 2 节列出的 SDK / Keil / SysConfig 绝对路径 |
| **Git reset** | 在工作区**不干净**时执行 `git reset --hard`（详见 §12.5 / §13.4） |

---

## 6. 需要特别请示的场景（白/黑名单未涵盖时）

- **引脚分配 / 硬件接线变化** → 请示（必须和 `.syscfg` 一起改）
- **算法选型**（PID 参数、滤波方式、路径规划、转向策略）→ 至少给 2 选 1 再问
- **新模块**（加蓝牙、加摄像头、加 OpenMV、加 NRF24L01 等）→ 请示（要先确认硬件到位）
- **多文件级联修改**（如改 UART 引脚影响 5 个文件）→ 列清单请用户确认
- **第三方库** → 请示（确认来源 / 协议 / 维护状态）
- **任何"在板子上跑"的操作**（烧录、跑例程、跑测速脚本）→ 必须显式确认
- **跨项目操作**（比如去改 `moban_test` 模板）→ 必须显式确认

---

## 7. 项目目录约定

```
D:\keiltiproject\new\ModuleTest\
├── AGENT_BEHAVIOR_RULES.md        ← 本文件
├── AGENT.md                        ← Agent 入口（摘要）
├── empty.syscfg                    ← SysConfig 入口
├── ti_msp_dl_config.c / .h        ← SysConfig 自动生成（不要手改）
├── main.c / empty.c                ← 主循环
├── README.md                       ← 项目说明
├── Doc/                            ← 笔记、H 题分析、原理图
├── BSP/                            ← 板级支持包（每模块一个子目录）
│   ├── motor/                      # MG310 电机驱动（PWM + 方向）
│   ├── encoder/                    # 霍尔编码器测速
│   ├── mpu6050/                    # I2C 通信 + 数据解析
│   ├── oled/                       # 0.96 寸 OLED 驱动
│   ├── lcd/                        # 1.8 寸 TFT LCD 驱动
│   └── grayscale/                  # 八路灰度传感器
├── Module/                         # 业务逻辑
│   ├── pid.c / .h                  # PID 控制器
│   ├── motor_ctrl.c / .h           # 电机控制
│   ├── motion.c / .h               # 运动学（差速、转弯）
│   └── path_plan.c / .h            # 路径 / 巡线策略
├── keil/                           # Keil 工程（模板已配好）
│   ├── empty_LP_MSPM0G3507_nortos_keil.uvprojx
│   └── syscfg_wrapper.bat
├── gcc/  iar/  ticlang/            # 其它工具链（按需）
├── scripts/                        ← Agent 工作流脚本（见 §13）
│   ├── auto_checkpoint.ps1         # 改完文件自动 commit
│   └── restore_last.ps1            # "恢复上一版"自动 reset
└── .vscode/                        # VSCode 智能提示配置（可选）
```

---

## 8. Agent Stack 速查

| Stack | 主 Agent | 副 Agent | 典型用途 |
|---|---|---|---|
| A | Claude | DeepSeek | 复杂设计、调试、算法分析 |
| B | Codex | DeepSeek | 代码补全、批量重构 |
| C | Trae | MiniMax-M3 | 端到端 IDE 内开发（你正在用的） |

**所有 Stack 共享本规范**。各 Agent 的入口规则文件（如 `AGENT.md` / `CLAUDE.md` / `.cursorrules`）应只放**对本文件的相对引用** + 精简版摘要，避免规范内容漂移。

---

## 9. 学习与成长约定（电赛导向）

针对电赛备赛，Agent 在帮用户时**应当**：
- **解释原理**：用 1-2 句话讲清"为什么这么写"，而不只是给代码
- **指出踩坑点**：比如 `DL_TimerA_*` 和 `DL_TIMER_*` 哪个是新版、I2C 死锁怎么办、PWM 频率怎么算
- **引导式问答**：当用户问"怎么写 PID"时，先讲 PID 三参数含义 + 调参顺序，**再**给代码
- **推荐官方资料**：必要时指向 `D:\ti\mspm0_sdk_2_02_00_05\examples\` 对应例程

针对电赛备赛，Agent **不应当**：
- 直接给完整长代码块而不解释关键点
- 跳过原理直接上"魔法"代码
- 在用户没学过的概念上突然堆砌（遇到要先解释）

---

## 10. 任务汇报模板（建议 Agent 回复时使用）

执行完一步后，**简要按以下格式汇报**：

```
✅ 完成：[做了什么]
📁 改动文件：[列文件]
🔍 验证：[怎么验证 / 下一步怎么测]
⚠️ 注意：[任何需要用户知道的风险或后续]
```

---

## 11. 变更日志

| 日期 | 变更 | 备注 |
|---|---|---|
| 2026-07-23 | 初版 | 用户口述 + Agent 整理 |
| 2026-07-23 | 新增 §12 Git 回退工作流 | 用户要求，配套 AGENT.md §🔄 章节 |
| 2026-07-23 | 新增 §13 自动保存与一键回退 | 用户要求 "Agent 改完自动 commit + 恢复上一版" |

---

## 12. Git 回退工作流（SOP — Agent 改代码前必读）

> 🎯 **本节目的**：让 Agent 在改坏代码时，用户能 **30 秒内一键恢复**，消除"AI 改了我不满意但回不去"的恐惧。

### 12.1 核心原则

1. **改之前先有锚点**：每次开始大改前，确保工作区是 clean 的（`git status` 无输出），或先 `git commit` 当前状态作为回滚锚点。
2. **改完先 diff 再满意**：`git diff` / `git status` 看清楚改了什么再决定是否 commit。
3. **三种回退方式按需取用**（见 §12.3），不要只会 `git reset --hard`。
4. **reflog 是后悔药**：`reset --hard` 后 commit 没真删，30 天内可用 `git reflog` 找回。

### 12.2 标准工作流（AI 改代码 → 用户回退）

```
   ┌─────────────────────────────────────────────┐
   │  0. 起点：git status 干净 / 有已 commit 的版本 │
   └────────────────┬────────────────────────────┘
                    ▼
   ┌─────────────────────────────────────────────┐
   │  1. Agent 开始改代码（BSP/ Module/ .syscfg） │
   └────────────────┬────────────────────────────┘
                    ▼
   ┌─────────────────────────────────────────────┐
   │  2. Agent 改完：git status + git diff 给用户看│
   └────────────────┬────────────────────────────┘
                    ▼
            ┌───────┴────────┐
            ▼                ▼
       满意 ✨            不满意 😡
            │                │
            ▼                ▼
     git add -A         选 12.3 三种之一回退
     git commit -m      （A 局部 / B 整体 / C 反向 commit）
```

### 12.3 三种回退方式

| 方式 | 命令 | 范围 | 是否删 commit | 何时用 |
|---|---|---|---|---|
| **A. 局部撤销** | `git checkout -- <文件>` | 单文件 | 否 | 还没 `add` / `commit`，只丢工作区改动 |
| **B. 整体回退** | `git reset --hard HEAD~N` | 全部文件 | 是（reflog 可救） | 已 commit，但 commit 没价值，干净扔掉 |
| **C. 反向 commit** | `git revert HEAD` | 全部文件 | 否（新增反向 commit） | 已 commit 且想**保留证据**（推荐默认） |

**推荐默认用 C**，因为：
- 历史可追溯（团队协作时最重要）
- 不会丢 commit（即使回退也留个"撤销"记录）
- 出问题还能再 revert 一次还原

### 12.4 常用命令速查

```bash
# --- 查看类 ---
git status                          # 工作区状态
git diff                            # 未暂存的具体改动
git diff --staged                   # 已 add 未 commit 的改动
git diff HEAD~1                     # 当前 vs 上一版
git log --oneline -10               # 最近 10 个 commit
git log --oneline --graph --all     # 图形化全分支
git reflog                          # HEAD 移动历史（含被 reset 删掉的）

# --- 回退类 ---
git checkout -- <file>              # A: 撤销单个文件
git restore <file>                  # A 的新写法（Git 2.23+）
git reset --hard HEAD~1             # B: 退 1 个 commit
git reset --hard <commit-hash>      # B: 退到指定 commit
git revert HEAD                     # C: 反向 commit（撤销最近一次）
git revert --no-commit HEAD         # C: 撤销但暂不 commit（可继续修改）

# --- 救命类 ---
git reflog                          # 列出所有 HEAD 历史
git reset --hard <reflog 中的 hash> # 把删掉的 commit 找回来（30 天内）
```

### 12.5 Agent 必须遵守的子规则（黑名单扩展）

- ❌ **禁止**在没有 `git status` 干净的前提下执行 `git reset --hard`（会把当前未 commit 的改动一起清掉）
- ❌ **禁止**用 `git push --force`（即使合理也必须先请示，§5 网络写操作）
- ⚠️ **强建议**：大改（涉及 ≥3 个文件）前先 `git commit -m "checkpoint: <意图>"` 留个锚点
- ⚠️ **强建议**：commit message 用中文描述"做了什么"而不是"为什么"，便于 `git log` 检索

### 12.6 Windows 编码坑（实测）

PowerShell 默认 GBK，`git log` 中文 commit 会乱码。**两种解法**：

```powershell
# 方法 1：单次会话设编码
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
git log --oneline

# 方法 2：永久写入 git config（已在本项目执行过）
git config core.quotePath false
git config i18n.commitEncoding utf-8
git config i18n.logOutputEncoding utf-8
```

或在 Trae IDE 左侧 **源代码管理** 面板看 commit 历史（GUI，不会乱码）。

### 12.7 演示记录（2026-07-23 已验证）

| 方式 | 命令 | 验证结果 |
|---|---|---|
| A | `git checkout -- empty.c` | ✅ buggy 代码清除，状态 clean |
| B | `git reset --hard HEAD~1` | ✅ HEAD 回到 initial commit，AI commit 消失 |
| C | `git revert HEAD` | ✅ 3 个 commit 保留，新增反向 commit |

---

## 13. 自动保存与一键回退（SOP — "恢复上一版" 机制）

> 🎯 **本节目的**：让用户用自然语言（"恢复上一版"）就能让 Agent 自动回退，**不需要记忆任何 git 命令**。
> 这是 §12 工作流的**自动化层**——本质上是把"commit / reset"封装成 Agent 必做动作和触发词响应。

### 13.1 核心机制

```
   ┌──────────────────────────────────────────────────────────┐
   │ 用户："帮我写个 LED 闪烁"                                  │
   └─────────────────────┬────────────────────────────────────┘
                         ▼
   ┌──────────────────────────────────────────────────────────┐
   │ Agent 改 empty.c / 加 BSP/led/...                         │
   └─────────────────────┬────────────────────────────────────┘
                         ▼
   ┌──────────────────────────────────────────────────────────┐
   │ Agent 改完：必须执行 auto_checkpoint.ps1                  │
   │  → 自动 git add -A && commit -m "auto: LED 闪烁"          │
   │  → 输出新 commit hash                                     │
   └─────────────────────┬────────────────────────────────────┘
                         ▼
   ┌──────────────────────────────────────────────────────────┐
   │ 用户说："恢复上一版" / "回退一版" / "undo"                 │
   └─────────────────────┬────────────────────────────────────┘
                         ▼
   ┌──────────────────────────────────────────────────────────┐
   │ Agent 识别触发词 → 执行 restore_last.ps1                  │
   │  → git reset --hard HEAD~1                                │
   │  → 报告"已回退"                                           │
   └──────────────────────────────────────────────────────────┘
```

### 13.2 助手脚本（位于 `scripts/`）

| 脚本 | 何时调用 | 命令 |
|---|---|---|
| `auto_checkpoint.ps1` | Agent **每次改完文件**后立即调用（必须） | `powershell -ExecutionPolicy Bypass -File scripts/auto_checkpoint.ps1 -Intent "<意图>"` |
| `restore_last.ps1` | 用户说触发词后 Agent 调用 | `powershell -ExecutionPolicy Bypass -File scripts/restore_last.ps1 [-N 1] [-All]` |

**为什么用 PowerShell 脚本而不是 bash**：
- 项目在 Windows 平台（Keil + PowerShell）
- PowerShell 的 UTF-8 处理在 Windows 上更可控
- 不依赖额外工具链

**脚本编码要求**（实测坑）：
- `.ps1` 文件**必须 UTF-8 with BOM**，否则 PowerShell 5 用 GBK 解析，中文报错
- 写入方式：`[System.IO.File]::WriteAllText($path, $content, (New-Object System.Text.UTF8Encoding $true))`

### 13.3 触发词 → 命令映射（Agent 必须识别）

| 用户说的话 | Agent 执行 |
|---|---|
| "恢复上一版" / "回退一版" / "撤销上次" / "undo" | `restore_last.ps1`（默认 N=1） |
| "恢复上上一版" / "再回退一次" / "再恢复一版" | `restore_last.ps1 -N 2` |
| "恢复 3 版" / "回退到第 3 次改动之前" | `restore_last.ps1 -N 3` |
| "恢复所有 AI 改动" / "回到我自己改的状态" | `restore_last.ps1 -All`（回到第一个非 `auto:` 的 commit） |
| "回退到某次具体的 commit"（用户提供 hash 或描述） | `git reset --hard <hash>`（执行前先 `git log` 给用户看） |

**模糊指令怎么办**：
- 用户说"回退一下"但没指明 N → 默认 N=1，先执行，再问"还要再回退吗？"
- 用户说"回到最开始" / "回到干净状态" → 用 `-All`

### 13.4 Agent 必须遵守的硬规则（黑名单扩展）

- ❌ **禁止**改完文件后**不**调用 `auto_checkpoint.ps1`（违反 = 违反 §3 强制准则，已加入 §4 白名单）
- ❌ **禁止**把 `auto: ` 前缀用于**手动用户 commit**——这是 Agent checkpoint 的专属前缀，便于 `restore_last.ps1 -All` 识别
- ❌ **禁止**在用户说"恢复上一版"时**反问**"您想回退到哪个 commit"——这违背"自动"承诺，直接执行 N=1
- ⚠️ **强建议**：commit message 的 intent 部分**用中文**且≤30 字，描述"做了什么"而不是"为什么"
  - ✅ `auto: LED 闪烁 1Hz`
  - ✅ `auto: MPU6050 I2C 初始化`
  - ❌ `auto: fix bug`（太模糊，git log 里搜不到）
  - ❌ `auto: 实现六轴姿态解算，使用 DMP 替代软件四元数融合，因为 DMP 更准...`（太长）

### 13.5 完整工作流（结合 §12）

```
1. Agent 收到任务（如 "加 LED 闪烁"）
2. Agent 改文件
3. Agent 调 auto_checkpoint.ps1 "LED 闪烁"  ← 关键，强制
4. Agent 用 §10 模板汇报
5. 用户回复，可能：
   a) "可以，继续"  →  Agent 继续
   b) "恢复上一版"  →  Agent 调 restore_last.ps1 → 报告"已回退到 ... 状态"
   c) "改一下 XX"  →  Agent 在 checkpoint 基础上继续改 → 再 checkpoint
```

### 13.6 与 §12 三种回退方式的协同

- **§12 方式 A**（局部撤销）→ **不推荐**用了，因为 auto-checkpoint 后整组改动是原子单位，撤销单个文件会破坏 checkpoint 完整性
- **§12 方式 B**（reset --hard）→ **就是 restore_last.ps1 做的事**
- **§12 方式 C**（revert）→ 当用户**明确**说"撤销但保留历史"时使用，普通"恢复上一版"**不用**这个（避免历史被反向 commit 污染）

### 13.7 演示记录（2026-07-23 已验证）

| 场景 | 命令 | 结果 |
|---|---|---|
| Agent 改 empty.c + auto-checkpoint | `auto_checkpoint.ps1 -Intent "测试改动"` | ✅ 新 commit `auto: 测试改动` |
| 用户说"恢复上一版" | `restore_last.ps1` | ✅ HEAD~1，empty.c 恢复 |
| 多次 checkpoint 后回退 2 版 | `restore_last.ps1 -N 2` | ✅ HEAD~2 |
| 回退所有 auto checkpoint | `restore_last.ps1 -All` | ✅ 回到第一个非 auto: commit |

### 13.8 异常处理

- **脚本不存在 / 路径错** → Agent 必须回退到直接调 `git` 命令（§12 的命令还在），不能因为脚本失败就拒绝工作
- **没初始化 git 仓库** → Agent 必须告知用户"需要先初始化 git"，不能直接 commit
- **用户在 auto-checkpoint 之外手动改了文件** → restore_last 时会**警告**"工作区有未 commit 改动"，但仍执行（reflog 可救）
- **PowerShell 中文乱码** → 见 §12.6 + §13.2 编码要求

---

> 🙏 **致 Agent**：本项目是用户在准备 2026 年电赛省赛，目的是"全方位提升"。请把用户当作**正在学**的工程师，而不是甲方。多讲一句原理、少塞一段黑盒代码，就是对他最大的帮助。
