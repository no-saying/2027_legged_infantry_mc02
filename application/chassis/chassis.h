#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>

/**
 * @brief 底盘应用初始化,请在开启rtos之前调用(目前会被RobotInit()调用)
 *
 */
void ChassisInit();

/* ---- 台架单电机力矩调试接口 ----
 * 通过 USB 命令 (W/J) 或 Ozone 直接改 chassis_bench 变量触发。
 * magic = 0xB3E5C001 使能; 改变 seq 触发一次, 超过 timeout_ms(<=1000) 自动归零。
 * wheel[0/1]: 左/右轮 N·m (直接下发, 不乘方向系数)
 * leg[0..3]: ID1..ID4 关节 N·m (OPEN_LOOP 直通)
 */
#define CHASSIS_BENCH_MAGIC 0xB3E5C001U

typedef struct
{
    volatile uint32_t magic;
    volatile uint32_t seq;
    volatile uint32_t timeout_ms;
    volatile float wheel[2];
    volatile float leg[4];
} ChassisBenchCmd_t;

extern ChassisBenchCmd_t chassis_bench;

/* 重力前馈总开关/系数 (0~1)。
 * 架子架起、腿不承重时必须置 0, 否则 80N 前馈会把腿往下顶出去。
 * 只有确认车体站在轮子上、腿在承重时才置 1。默认 0(安全)。 */
extern volatile float chassis_gravity_ff_scale;

/* ---- 台架 LQR 方向测试 ----
 * USB 命令 L,<pitch参考deg>,<摆角参考deg>,<ms>
 * 不依赖 FSM/MATURE, 直接用当前状态算 LQR 并小幅输出, 用于验证方向。
 * 输出缩放 0.1: 轮 ≈±0.6 N·m, 摆矩 ≈±5 N·m。 */
#define CHASSIS_LQRTEST_MAGIC 0xB3E5C004U

typedef struct
{
    volatile uint32_t magic;
    volatile uint32_t seq;
    volatile uint32_t timeout_ms;
    volatile float pitch_ref_deg;
    volatile float swing_ref_deg;
} ChassisLqrTestCmd_t;

extern ChassisLqrTestCmd_t chassis_lqrtest;

/* ---- 台架腿长闭环调试接口 ----
 * USB 命令 H,<左腿长mm>,<右腿长mm>,<ms> 或 Ozone 改变量触发。
 * 腿长环: LegLengthCtrl -> F_l -> OutputMap(J^T/A^T) -> DM 力矩。 */
#define CHASSIS_LEGTEST_MAGIC 0xB3E5C002U

typedef struct
{
    volatile uint32_t magic;
    volatile uint32_t seq;
    volatile uint32_t timeout_ms;
    volatile float leg_len[2]; /* 左右腿长参考, m */
} ChassisLegTestCmd_t;

extern ChassisLegTestCmd_t chassis_legtest;

/* ---- 台架轮子速度环调试接口 ----
 * USB 命令 S,<左rpm>,<右rpm>,<ms> 或 Ozone 改变量触发。
 * 走 DJI 内部速度环 (speed_PID), 速度单位 rpm (speed_aps)。 */
#define CHASSIS_WHEELSPEED_MAGIC 0xB3E5C003U

typedef struct
{
    volatile uint32_t magic;
    volatile uint32_t seq;
    volatile uint32_t timeout_ms;
    volatile float speed[2]; /* 左右轮速度参考, rpm */
} ChassisWheelSpeedTest_t;

extern ChassisWheelSpeedTest_t chassis_wheelspeed;

/* ---- 台架髋关节(摆角)闭环调试接口 ----
 * USB 命令 T,<左摆角deg>,<右摆角deg>,<ms> 或 Ozone 改变量触发。
 * 竖直为 0°, 正 = 腿向后摆 (PDF 8.1)。腿长保持触发时的实测值,
 * 摆角 PID -> M_theta, 与腿长环 F_l 一起经 J^T 下发。 */
#define CHASSIS_HIPTEST_MAGIC 0xB3E5C005U

typedef struct
{
    volatile uint32_t magic;
    volatile uint32_t seq;
    volatile uint32_t timeout_ms;
    volatile float swing_deg[2]; /* 左右摆角参考, deg */
} ChassisHipTestCmd_t;

extern ChassisHipTestCmd_t chassis_hiptest;

/* 主控制平衡使能开关: USB 命令 B,1 使能 / B,0 关闭, 默认 0(安全)。
 * 关闭时 MATURE 也只做安全保持(零力矩), 台架架起车体时不会空转轮子。 */
extern volatile uint8_t chassis_balance_arm;

/**
 * @brief 底盘应用任务,放入实时系统以一定频率运行
 *
 */
void ChassisTask();

#endif // CHASSIS_H