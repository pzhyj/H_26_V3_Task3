# 控制系统数学建模与分析

> 本文从控制理论角度推导球杆系统的数学模型、传递函数和 PID 控制器设计。

---

## 1. Ball-on-Beam 物理模型

### 1.1 系统描述

```
                钢球 (⌀1cm)
                  ●
  ════════════════════╗  ← PPR 水管凹槽 (25cm)
  ▲                   ║
铰链 (h≥5cm)          ╚═══ 舵机 (控制右端高度)
```

- 摆杆长度: L = 25cm
- 铰链高度: h ≥ 5cm
- 摆杆倾角: θ (rad)，正=右端高于左端
- 球位置: x (cm)，O 点为 0，正=向铰链方向

### 1.2 动力学方程

钢球沿摆杆凹槽滚动的受力分析：

```
沿摆杆方向受力:
  m·a = m·g·sin(θ) - F_friction

其中:
  m  = 钢球质量 (≈4g, ⌀1cm 钢球)
  g  = 9.81 m/s²
  a  = 球沿摆杆的加速度
  θ  = 摆杆相对水平面的倾角
  F_friction = 滚动摩擦 + 凹槽约束力
```

**小角度近似**（θ < 10° = 0.175 rad）：

```
sin(θ) ≈ θ

a ≈ g·θ   (忽略摩擦力)
```

### 1.3 传递函数推导

```
θ(t) → a(t) → v(t) → x(t)

a(t) = g·θ(t)          (加速度 ∝ 倾角)
v(t) = ∫a(t)dt         (速度 = 积分加速度)
x(t) = ∫v(t)dt         (位置 = 积分速度)

拉普拉斯变换:
  X(s) = g · θ(s) / s²

传递函数:
  G(s) = X(s) / θ(s) = g / s²
```

**球杆系统是双积分系统**，意味着：
- 开环阶跃响应：摆杆倾斜 → 球持续加速 → **永远不停**
- 纯 P 控制器：等幅振荡（临界稳定）
- **必须用 PD 或 PID 才能稳定**

### 1.4 球杆到舵机的映射

```
舵机角度 (α) → 连杆位移 → 摆杆右端高度变化 → 摆杆倾角 (θ)

近似关系（实验测定）:
  θ ≈ K_servo × (α - α_center)

其中:
  α_center = 舵机使摆杆水平时的 PWM 值
  K_servo = 比例系数 (rad/PWM)
```

---

## 2. 级联 PID 控制器设计

### 2.1 为什么用级联结构？

单环 PID 直接控制球位置 → 舵机 有两个问题：
1. 球速度信息缺失（只用位置误差），阻尼不足
2. 摆杆倾角作为中间变量未被直接反馈

级联 PID 的优势：
- 外环（位置环）：低频，处理球的目标位置跟踪
- 内环（姿态环）：高频，快速抑制摆杆倾角扰动

### 2.2 外环：球位置 PID

```
输入: target_x (cm) — 球的目标位置
反馈: ball_x (cm)  — 摄像头检测的球实时位置
输出: θ_desired (rad) — 期望的摆杆倾角

error_x = target_x - ball_x

P 项: Kp_outer × error_x
     — 距离目标越远，倾角越大（球加速越快）

D 项: Kd_outer × (error_x - prev_error_x) / dt
     — 接近目标时减速（提供阻尼）

I 项: Ki_outer × ∫error_x·dt
     — 消除稳态误差（摆杆不完全水平导致的偏移）
     注意：小球杆系统 I 项很容易 windup，Ki_outer 应很小

θ_desired = Kp_outer × error_x + Kd_outer × d(error_x)/dt + Ki_outer × ∫error_x·dt

限幅: θ_desired ∈ [-θ_max, +θ_max]
     θ_max ≈ 7° ≈ 0.122 rad (由舵机行程限制)
```

### 2.3 内环：摆杆倾角 PID

```
输入: θ_desired (rad) — 外环输出的期望倾角
反馈: θ_actual (rad)  — MPU6050 测得的实际倾角
输出: servo_pwm — 舵机 PWM 值

error_θ = θ_desired - θ_actual

P 项: Kp_inner × error_θ
     — 摆杆没到位就继续驱动

D 项: Kd_inner × d(error_θ)/dt
     — 抑制摆杆震荡

servo_pwm = CENTER_PWM + Kp_inner × error_θ + Kd_inner × d(error_θ)/dt

CENTER_PWM = 1500 (摆杆水平时的舵机 PWM)
PWM 范围  = 1000~2000 (对应 ±7° 倾角)
```

### 2.4 前馈补偿

小车运动对球产生惯性力干扰，等价于摆杆倾角变化：

```
小车加速 a_car → 球感受惯性力 -m·a_car
等价倾角变化: Δθ_eq = -a_car / g

前馈补偿: θ_desired += a_car / g

类似地，弯道离心力:
a_centrifugal = v² / r
Δθ_eq = v² / (r·g)
前馈: θ_desired += (v²/r) / g (向弯道外侧倾斜)
```

---

## 3. PID 参数初始值设计

### 3.1 理论估算

```
外环 Kp_outer:
  球在 25cm 摆杆上的最大加速度 = g·θ_max ≈ 9.81×0.122 ≈ 1.2 m/s²
  从端点(-12.5cm)回到 O 需要时间: t = √(2×0.125/1.2) ≈ 0.46s
  如果目标 t_settle ≈ 1s:
  Kp_outer ≈ g / (ω_n²) 按二阶系统带宽估算
  初始值建议: 0.05~0.15 rad/cm

外环 Kd_outer:
  ζ = 0.7 (临界阻尼比)
  Kd_outer ≈ 2ζ√(Kp_outer×g) / g
  初始值建议: 0.02~0.05 rad/(cm/s)

内环 Kp_inner:
  舵机带宽远高于球位置环
  Kp_inner ≈ 500~1500 (PWM/rad)
  初始值建议: 800

内环 Kd_inner:
  初始值建议: 50~150
```

### 3.2 实测建议初始值

| 参数 | 初始值 | 单位 | 调大效果 | 调小效果 |
|------|--------|------|---------|---------|
| Kp_outer | 0.08 | rad/cm | 球响应快，可能震荡 | 球响应慢 |
| Ki_outer | 0.01 | rad/(cm·s) | 消除静差 | 积分慢 |
| Kd_outer | 0.03 | rad/(cm/s) | 阻尼大，过冲小 | 阻尼小 |
| Kp_inner | 800 | PWM/rad | 摆杆响应快 | 摆杆滞后 |
| Kd_inner | 100 | PWM/(rad/s) | 抑制摆杆震荡 | 抑制弱 |

---

## 4. 小车运动前馈模型

### 4.1 加速/减速前馈

```
Δθ_accel = -a_car / g

a_car 从编码器差分获取:
  a_car = (v_now - v_prev) / dt
  v_now = (vL + vR) / 2
```

### 4.2 弯道离心力前馈

```
弯道半径: R = 50cm = 0.5m (赛道 BC/DA 半圆弧)
离心加速度: a_c = v² / R
等价倾角: Δθ_c = a_c / g = v² / (R·g)

算例: 小车速度 v = 0.2 m/s
      a_c = 0.04 / 0.5 = 0.08 m/s²
      Δθ_c = 0.08 / 9.81 ≈ 0.008 rad ≈ 0.46°
      → 舵机补偿量 ≈ 800 × 0.008 ≈ 6 PWM 值

      小车速度 v = 0.5 m/s
      a_c = 0.25 / 0.5 = 0.5 m/s²
      Δθ_c = 0.5 / 9.81 ≈ 0.051 rad ≈ 2.9°
      → 舵机补偿量 ≈ 800 × 0.051 ≈ 41 PWM 值
```

---

## 5. 仿真验证思路（可选）

如果时间允许，用 Python 仿真验证 PID 参数：

```python
# ball_beam_sim.py — 用于离线调参
import numpy as np

g = 9.81        # m/s²
L = 0.25        # m，摆杆长度
dt = 0.01       # 10ms 控制周期

# 系统状态 [x, v, theta]
# x: 球位置 (m), v: 球速度 (m/s), theta: 摆杆倾角 (rad)

Kp_out, Kd_out = 8.0, 3.0   # 换算为 m 单位
target = 0.0

x, v, theta = -0.12, 0, 0   # 初始: 球在 -12cm

for i in range(500):         # 5 秒仿真
    error = target - x
    theta_des = Kp_out * error - Kd_out * v   # PD 控制
    theta_des = np.clip(theta_des, -0.12, 0.12)
    
    # 摆杆动态 (简化为一阶惯性)
    theta += (theta_des - theta) * 20 * dt
    
    # 球动态
    a = g * theta
    v += a * dt
    x += v * dt
    
    if i % 20 == 0:
        print(f"t={i*dt:.1f}s x={x:.3f}m v={v:.3f}m/s")
```

---

## 6. 调参流程（现场操作）

```
Step 1: 内环调试（MSPM0 + MPU6050 + 舵机）
  - 设置 Kp_outer=0, Kd_outer=0
  - 手动给定 θ_desired 阶跃（如 0→+3°）
  - 调 Kp_inner, Kd_inner 使摆杆快速到位不震荡

Step 2: 外环调试（加摄像头球检测）
  - 设置 Ki_outer=0
  - 球从 +5cm 释放，看回到 O 的响应
  - 调 Kp_outer 使球快速回来
  - 调 Kd_outer 消除过冲

Step 3: 静态验证（第3题）
  - 执行 O→+5→-5→O 序列
  - 看是否 5s 内完成且误差≤1cm

Step 4: 前馈调试（加小车运动）
  - 小车巡线，打开加速前馈
  - 入弯加离心力前馈
  - 调前馈系数

Step 5: 全场联调
  - 按评分表逐项测试
```
