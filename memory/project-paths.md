---
name: project-paths
description: 项目开发环境绝对路径
metadata:
  type: reference
---

# 开发环境路径

| 工具 | 路径 |
|------|------|
| MSPM0 SDK | `D:\ti\mspm0_sdk_2_02_00_05` |
| Keil MDK | `D:\Keil5\UV4` |
| SysConfig | `D:\ti\sysconfig_1.21.1` |
| 模板参考 | `D:\keiltiproject\new\empty`（只读！） |
| 当前项目 | `D:\keiltiproject\new\ModuleTest` |

**规则：不要询问或修改这些路径。模板工程只允许 read/grep。**

**Why:** 路径假设是 Windows 开发环境的固定配置，修改会导致编译链中断。

**How to apply:** SDK 例程搜索路径 → `D:\ti\mspm0_sdk_2_02_00_05\examples\`，不要硬编码其他路径。
