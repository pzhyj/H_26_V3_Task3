---
name: motor-b-direction-inverted
description: Motor B (right wheel) physical wiring direction is reversed vs Motor A, fixed in code
metadata:
  type: project
---

Motor B (右轮) 的物理接线方向与 Motor A 相反。实测上电自检时右轮往后转动。

**修复方式:** 在 `motor.c` 的 `Motor_Set_Speed()` 和 `Motor_SelfTest()` 中交换了 BIN1/BIN2 控制逻辑:
- Motor A (正常): FWD → IN1=1, IN2=0; REV → IN1=0, IN2=1
- Motor B (已反转): FWD → BIN1=0, BIN2=1; REV → BIN1=1, BIN2=0

**Why:** 用户不想改变物理接线，所以用代码适配。

**How to apply:** 调用 API 时正常使用 `MOTOR_DIR_FWD`/`MOTOR_DIR_REV` 即可，无需关心底层差异。如果将来更换电机或重接线后方向又反了，在 `motor.c` 中恢复标准逻辑即可。

**Related checkpoint:** 用户说"回到自检延时未适配 80MHz 这一版本"时应恢复到 commit `553f921`（包含延时修复+方向反转）。

**Related docs:**
- [[pin_wiring]] - 已添加 Motor B 方向反转说明
- [[wiring_and_config_table]] - 已标注 Motor B 方向反转
