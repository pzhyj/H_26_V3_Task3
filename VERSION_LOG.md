# 版本回退日志 — VERSION LOG

> 📋 **本文档记录每次代码提交的版本号、Commit Hash 和修改概述。**
>
> ⚠️ **回退说明**：
> - 使用 `git checkout <hash>` 回退到指定版本
> - 查看完整版本历史：`git log --oneline`

---

## 版本列表

| 版本 | Commit Hash | 日期 | 修改概述 |
|------|-------------|------|----------|
| **Phase9** | `f93a01f` | 2026-07-30 | 文档注释同步 motor.h/delay.c/pid.c 全部修正 |
| **Phase8** | `288cb44` | 2026-07-30 | M10速度曲线+UART PID在线调参+蓝牙串口通信协议 |
| **Phase7** | `1179043` | 2026-07-30 | Phase7: LCD UI重设计 lcd_ui.h/c + M0/M1全面仪表盘布局 |
| **Phase6** | `8a071c1` | 2026-07-30 | Phase6: 全模式速度提升 + LCD边界保护宏(CLAMP_Y/CLAMP_X) |
| **Phase5** | `3156cc3` | 2026-07-30 | Phase5: M6位置记忆完全重写 MPU6050航向+编码器测距 无限监控 |
| **v2.0** | *(当前)* | 2026-07-31 | **重大重构：聚焦H题Task2** — 删除M3-M9模式，M2升级为多阶段循线一圈状态机(赛道分段+弯道前馈+里程计停车+计时)，移植H_26_V2文档，robot_params扩展至7段 |

---

## 回退命令速查

```bash
# 查看所有版本
git log --oneline

# 回退到指定版本
git checkout <hash>

# 回到最新版本
git checkout main
```

---

> 📌 **当前最新版本：v2.0** | 分支: `main`
