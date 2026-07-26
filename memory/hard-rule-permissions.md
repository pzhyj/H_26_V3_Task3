---
name: hard-rule-permissions
description: 操作权限白名单/黑名单硬性规则
metadata:
  type: reference
---

# 操作权限硬性规则

## 白名单（直接做）
- 读文件、查代码、搜 SDK 例程
- 新建/修改 `BSP/` `Mode/` `Control/` `LIB/` 下的 `.c` `.h` `.syscfg`
- 改 Keil 工程 include path / 宏定义
- 运行 `syscfg_wrapper.bat` 重生成配置
- Keil Build/Rebuild（不烧录）
- 改完文件后调 `auto_checkpoint.ps1`

## 黑名单（必须先确认）
- **删任何文件/目录** → 显式确认
- **烧录/写 Flash** → 显式确认
- **改路径**（SDK/Keil/SysConfig 绝对路径）→ 先问
- **改启动文件/链接脚本** → 禁止
- **修改模板工程** `D:\keiltiproject\new\empty` → 只读

## 需要请示的场景
- 引脚分配变更、算法选型、新模块添加
- 多文件级联修改、第三方库引入

**Why:** 删除和烧录是不可逆操作；路径假设工程环境一致性。

**How to apply:** 执行前检查操作类型，黑名单操作先列举再等用户确认。
