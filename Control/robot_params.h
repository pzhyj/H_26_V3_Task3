/**
 * @file    robot_params.h
 * @brief   智能小车公共参数 — 所有模式共享的物理常数和 PWM 模型
 *
 * 【设计目的】
 *   消除 mode_straight.c / mode_line_track.c / motion_controller.h 等文件中
 *   重复定义的 PWM_OFFSET / PWM_SLOPE / TRACK_WIDTH_MM 等宏。
 *   所有模式通过包含本文件获得统一的参数定义，修改一处即可全局生效。
 *
 * 【参数分类】
 *   §1 PWM 线性模型 — BASE_PWM = OFFSET + SLOPE × 速度(cm/s)
 *   §2 底盘物理参数 — 轮径、轮距、编码器参数
 *   §3 减速默认值   — 各模式通用的减速度、末速度、刹车距
 *   §4 右轮补偿     — 硬件动力不平衡修正系数
 *   §5 循线PID默认值 — 转向PID + 速度PID
 *   §6 赛道分段参数 — H题Task2 循线一圈轨道
 *   §7 M2任务参数   — 速度、时间限制
 *
 * 【使用方式】
 *   #include "../Control/robot_params.h"   // 从 Mode/ 目录
 *   #include "robot_params.h"              // 从 Control/ 目录
 */

#ifndef __ROBOT_PARAMS_H
#define __ROBOT_PARAMS_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 *  §1 PWM 线性模型参数
 * ============================================================================
 *
 * 【什么是 PWM 线性模型？】
 *   TB6612 电机驱动芯片通过 PWM 占空比控制电机电压，从而控制转速。
 *   理想情况下 PWM 和速度成正比，但实际存在静摩擦（需要一定 PWM 才能启动）
 *   和效率损耗。我们用线性模型近似：
 *
 *     BASE_PWM = PWM_OFFSET + PWM_SLOPE × 目标速度(cm/s)
 *
 *   - PWM_OFFSET: 静摩擦补偿，即使速度为 0 也需要这个 PWM 来克服静摩擦
 *   - PWM_SLOPE:  每增加 1cm/s 目标速度需要增加多少 PWM 值
 *
 * 【如何标定？】
 *   运行 M9 PWM 标定模式，固定 PWM 从 200 逐步到 700，
 *   记录每个 PWM 下的稳态速度，线性回归得出 OFFSET 和 SLOPE。
 *   标定公式: speed = (PWM - OFFSET) / SLOPE
 *   反算公式: PWM  = OFFSET + SLOPE × speed
 *
 * 【当前值来源】
 *   JGB37-520 电机实测标定（2026-07-27）
 */

/** 静摩擦补偿 PWM — 电机刚好开始转动所需的最小 PWM 值
 *  调大: 低速更有力, 但高速会偏快(模型过估计)
 *  调小: 低速可能转不动(无法克服静摩擦)
 *  推荐范围: 80~150 */
#define ROBOT_PWM_OFFSET            120

/** PWM 斜率 — 每增加 1cm/s 目标速度需增加的 PWM 值
 *  调大: 同等速度输出更高 PWM, 车更快但可能打滑
 *  调小: 同等速度输出更低 PWM, 车更慢但更节能
 *  推荐范围: 7~12
 *  标定值: 9.1 (JGB37-520 实测) */
#define ROBOT_PWM_SLOPE             9.1f

/** TIMA0 PWM 最大值 — 定时器周期 1000, 比较值范围 0~999
 *  占空比 = PWM值 / 1000 × 100%
 *  0=0%, 500=50%, 999=99.9% */
#define ROBOT_PWM_MAX               999

/* ============================================================================
 *  §2 底盘物理参数
 * ============================================================================
 *
 * 【轮径选择】
 *   68mm 轮胎是 JGB37-520 电机配套的常见规格。
 *   轮径直接影响距离计算: 实测 102cm 直线 → 脉冲数反推每脉冲距离。
 *
 * 【轮距测量】
 *   用游标卡尺测左右轮中心间距。轮距影响:
 *   - 角速率计算: ω = (vR - vL) / 轮距
 *   - 转弯时内外轮速度比: vL/vR = (R - 轮距/2) / (R + 轮距/2)
 */

/** 车轮直径 (mm) — 游标卡尺实测 */
#define ROBOT_WHEEL_DIAMETER_MM     68.0f

/** 车轮周长 (mm) — π × 直径 */
#define ROBOT_WHEEL_CIRCUMFERENCE_MM 213.63f

/** 左右轮中心间距 (mm) — 游标卡尺实测, 影响航向纠正和里程计精度
 *  调大: 角速率计算值变小 (纠正更弱)
 *  调小: 角速率计算值变大 (纠正更强, 可能震荡) */
#define ROBOT_TRACK_WIDTH_MM        220.0f

/* ============================================================================
 *  §3 编码器参数 (JGB37-520 霍尔编码器)
 * ============================================================================
 *
 * 【PPR 计算】
 *   电机轴磁极对数: 11 PPR (JGB37-520 规格书)
 *   减速比:         1:18.8
 *   输出轴每转脉冲: 11 × 18.8 = 206.8 ≈ 207 (A 相单边沿)
 *   双边沿计数:     207 × 2 = 414 PPR (上升沿+下降沿各计 1 次)
 *
 * 【每脉冲距离标定】
 *   理论值: 213.63mm / 414 = 0.516mm/pulse
 *   实测标定: 令小车走 102cm, 左右编码器平均脉冲数 ≈ 1972
 *             1020mm / 1972 = 0.517mm/pulse
 *   差异来源: 轮胎变形、生产公差、地面摩擦力
 *
 * 【M 法测速】
 *   在固定时间窗口(10ms)内统计脉冲数 ΔN:
 *   speed(mm/s) = ΔN × 0.517mm / 0.01s = ΔN × 51.7
 *   speed(cm/s) = ΔN × 5.17
 */

/** 编码器每转脉冲数 (双边沿) */
#define ROBOT_ENCODER_PPR           414

/** 每个编码器脉冲对应的行驶距离 (mm) — 实测标定值
 *  标定方法: 小车直线行驶 102cm, 取左右编码器脉冲数的平均值
 *  如果实际距离偏差大, 重新标定此值 */
#define ROBOT_MM_PER_PULSE          0.517f

/* ============================================================================
 *  §4 右轮动力补偿
 * ============================================================================
 *
 * 【为什么需要补偿？】
 *   实测右轮物理动力比左轮弱 (可能是电机个体差异或机械安装差异)。
 *   同样的 PWM 下右轮转得比左轮慢, 导致小车自然左偏。
 *
 * 【补偿方式】
 *   右轮 BASE_PWM = 计算值 × ROBOT_PWM_RIGHT_FACTOR
 *   FACTOR > 1.0 → 增强右轮 (当前值 1.01 = 增强 1%)
 *
 * 【如何确定补偿量？】
 *   1. 运行 M1 直线模式, 看 stop() 时 LCD 显示的 L/R 行程比
 *   2. L/R > 1.0 → 左轮走得多 → 右轮偏弱 → 增大 FACTOR
 *   3. L/R < 1.0 → 右轮走得多 → 左轮偏弱 → 减小 FACTOR
 *   4. 微调幅度建议: ±0.005 (0.5%) 每次
 *
 * 【历史值】 0.93(错误) → 1.07(纠正过猛) → 1.02 → 1.01(当前)
 */

/** 右轮 PWM 系数 — 补偿右轮动力偏弱
 *  调大: 右轮更强, 抵消左偏
 *  调小: 右轮更弱
 *  推荐范围: 0.90~1.10 */
#define ROBOT_PWM_RIGHT_FACTOR      1.01f

/* ============================================================================
 *  §5 减速控制默认值
 * ============================================================================
 *
 * 【梯形速度曲线】
 *   加速段(开环) → 巡航段(速度PID) → 减速段(线性降速) → 硬刹车(直接刹停)
 *
 * 【减速段原理】
 *   刹车距 d_brake = v² / (2×a)
 *   其中 v=当前速度, a=减速度
 *   当剩余距离 < d_brake 时, 速度线性降至 MIN_END_SPEED
 *   当剩余距离 < HARD_BRAKE_DIST 时, 直接刹停
 */

/** 减速度 (cm/s²) — 值越大刹车越急
 *  调大: 刹得快, 但可能点头/打滑
 *  调小: 刹得平缓, 但滑行距离长
 *  推荐范围: 15~40 */
#define ROBOT_DECEL_CM_S2           25.0f

/** 硬刹车前的末速度 (cm/s) — 低于此速度后直接刹停
 *  调大: 刹得更干脆, 但可能未到位
 *  调小: 爬行到更精确位置, 但低速时编码器噪声可能导致跑偏
 *  推荐范围: 8~20 */
#define ROBOT_MIN_END_SPEED_CM_S    22.0f

/** 硬刹车触发距离 (mm) — 剩余距离小于此时直接 Motor_Stop()
 *  调大: 刹得更早, 可能不到目标距离
 *  调小: 更精确到位, 但可能超程
 *  推荐范围: 5~30 */
#define ROBOT_HARD_BRAKE_DIST_MM    10.0f

/* ============================================================================
 *  §5 循线 PID 默认值
 * ============================================================================
 *
 * 这些是推荐的初始值，各模式可在 init() 中覆盖。
 * M2 循线一圈使用这些参数作为起点。
 */

/** 巡线转向 Kp — 线位置偏差(灰度值) → 差速(mm/s)
 *  增大: 弯道切得更猛, 但直道会蛇形摆动
 *  推荐范围: 1.0~4.0 */
#ifndef STEER_KP
#define STEER_KP                    2.5f
#endif

#ifndef STEER_KI
#define STEER_KI                    0.05f
#endif

#ifndef STEER_KD
#define STEER_KD                    0.4f
#endif

#ifndef STEER_DEADBAND
#define STEER_DEADBAND              2.0f
#endif

#ifndef STEER_OUTPUT_MAX
#define STEER_OUTPUT_MAX            350.0f
#endif

#ifndef STEER_SEP_THRESHOLD
#define STEER_SEP_THRESHOLD         20.0f
#endif

#ifndef STEER_INTEGRAL_MAX
#define STEER_INTEGRAL_MAX          150.0f
#endif

/* ---- 速度 PID 默认值 (使用 #ifndef 避免与 speed_controller.h 冲突) ---- */

#ifndef SPEED_KP
#define SPEED_KP                    16.0f
#endif

#ifndef SPEED_KI
#define SPEED_KI                    1.0f
#endif

#ifndef SPEED_KD
#define SPEED_KD                    0.0f
#endif

#ifndef SPEED_DEADBAND
#define SPEED_DEADBAND              0.5f
#endif

#ifndef SPEED_OUTPUT_MAX
#define SPEED_OUTPUT_MAX            550.0f
#endif

#ifndef SPEED_OUTPUT_MIN
#define SPEED_OUTPUT_MIN           -300.0f
#endif

#ifndef SPEED_INTEGRAL_MAX
#define SPEED_INTEGRAL_MAX          300.0f
#endif

#ifndef SPEED_INTEGRAL_MIN
#define SPEED_INTEGRAL_MIN         -200.0f
#endif

#ifndef SPEED_SEP_THRESHOLD
#define SPEED_SEP_THRESHOLD         20.0f
#endif

#ifndef SPEED_EMA_ALPHA
#define SPEED_EMA_ALPHA             0.4f
#endif

#ifndef SPEED_PWM_SLEW_LIMIT
#define SPEED_PWM_SLEW_LIMIT        200
#endif

/* ============================================================================
 *  §6 赛道分段参数 (H题 Task2 循线一圈)
 * ============================================================================
 *
 * 【赛道形状 (从A点顺时针)】
 *   A→B: 直线 150cm
 *   B→C: 半圆弧(右转) ≈157cm (R=50cm, 弧长=π×50)
 *   C→D: 直线 150cm
 *   D→A: 半圆弧(右转) ≈157cm
 *   总周长: 150+157+150+157 = 614cm
 *
 * 【弯道前馈原理】
 *   纯 PID 循线在弯道会抖动，因为 PID 必须"看到偏差"才纠正，
 *   存在传感器→计算→执行延迟。弯道曲率已知，可以提前加前馈。
 *   根据编码器里程计判断当前处于直道还是弯道，
 *   在弯道段叠加固定差速偏置，PID 只负责微调。
 *
 * 【CURVE_STEER_BIAS 推导 (配合弯道降速)】
 *   弯道目标速度 = TASK2_SPEED × CURVE_SPEED_FACTOR ≈ 35×0.70 = 24.5cm/s
 *   v=24.5cm/s, R=50cm, ω=v/R=0.49rad/s
 *   v_left−v_right = ω×track_width = 0.49×22 = 10.8cm/s
 *   steer_bias = 10.8/0.05 ≈ 216 mm/s (100%补偿)
 *   200 mm/s = 91%补偿, PID 只负责 9% 微调 → 弯道丝滑不抖
 */

/** AB 直道结束位置 (cm) */
#define SEG_AB_STRAIGHT_END_CM      150.0f

/** BC 半圆弧结束位置 (cm) = 150 + π×50 ≈ 307 */
#define SEG_BC_CURVE_END_CM         312.0f

/** CD 直道结束位置 (cm) = 307 + 150 */
#define SEG_CD_STRAIGHT_END_CM      457.0f

/** 赛道总周长 (cm) = 150+157+150+157 */
#define TRACK_TOTAL_LENGTH_CM       614.0f

/** 弯道固定差速偏置 (mm/s) — 正值=右转
 *  200 = 91% 补偿 (配合弯道降速 25cm/s), PID 微调即可 */
#define CURVE_STEER_BIAS            350.0f

/** 弯道速度系数 — 弯道目标速度 = TASK2_SPEED × 此值
 *  0.88: 直道 35cm/s → 弯道 30.8cm/s, 保证稳定过 R=50cm 半圆弧 */
#define CURVE_SPEED_FACTOR          0.88f

/** 弯道过渡区长度 (cm) — 出入口各 15cm 偏置渐变 */
#define CURVE_TRANSITION_CM         20.0f

/* ============================================================================
 *  §7 M2 任务参数 (H题 Task2)
 * ============================================================================ */

/** M2 巡航速度 (cm/s) — 直道全速
 *  调大: 更快完成，但弯道可能冲出
 *  调小: 更稳定，但可能超时(>20s) */
#define TASK2_SPEED_CM_S            35.0f

/** M2 最大允许时间 (s) — 题设 ≤20s */
#define TASK2_MAX_TIME_S            19.0f

/** M2 超时保护 (s) — 题设 + 10s 余量 */
#define TASK2_TIMEOUT_S             30.0f

/** 启停线检测: 灰度全黑通道数阈值
 *  ≥4 路同时见黑 → 确认十字交叉/启停线 */
#define STOP_LINE_CHANNEL_THRESHOLD 4

/** 起跑保护距离 (cm) — 行驶超过此距离后才允许检测启停线 */
#define START_GUARD_DIST_CM         50.0f

/** 停车精度要求 (cm) — 题设 ≤2cm */
#define TASK2_STOP_TOLERANCE_CM     2.0f

/** 减速触发提前量 (cm) — 检测到启停线后, 距总长还有此距离时开始减速 */
#define DECEL_TRIGGER_MARGIN_CM     30.0f

#ifdef __cplusplus
}
#endif

#endif /* __ROBOT_PARAMS_H */
