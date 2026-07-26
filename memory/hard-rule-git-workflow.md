---
name: hard-rule-git-workflow
description: Git自动保存和回退工作流硬性规则
metadata:
  type: reference
---

# Git 工作流硬性规则

1. **改完文件后必须调** `powershell -ExecutionPolicy Bypass -File scripts/auto_checkpoint.ps1 -Intent "<中文意图>"`
2. Commit message 用 `auto: <中文简述>` 前缀，≤30字，描述做了什么。
3. 用户说"恢复上一版"/"回退一版"/"撤销上次"/"undo" → 直接调 `restore_last.ps1`（默认N=1），不要反问。
4. 用户说"回退到最开始"→ `restore_last.ps1 -All`。
5. 禁止在工作区不干净时执行 `git reset --hard`。
6. 禁止 `git push --force`。
7. 大改（≥3个文件）前先 `git commit -m "checkpoint: <意图>"` 留锚点。

**Why:** Windows + PowerShell 环境下 Git 中文处理有编码坑（GBK vs UTF-8），脚本已处理这些坑。

**How to apply:** 每次代码修改完成后立即调 auto_checkpoint.ps1，Intent 参数用中文简要说明。
