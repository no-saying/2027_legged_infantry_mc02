/**
 * @file chassis_debug.h
 * @brief 台架调试接口与连续录波 (2026-12-10 从 chassis.c 拆出)
 *
 * 本模块只服务于台架/调试:
 *   - 台架单电机力矩      chassis_bench      (W/J, magic 0xB3E5C001)
 *   - 腿长闭环            chassis_legtest    (H,   magic 0xB3E5C002)
 *   - 轮子速度环          chassis_wheelspeed  (S,   magic 0xB3E5C003)
 *   - LQR 方向测试        chassis_lqrtest     (L,   magic 0xB3E5C004)
 *   - 髋关节摆角闭环      chassis_hiptest     (T,   magic 0xB3E5C005)
 *   - 重力前馈总开关/系数 chassis_gravity_ff_scale
 *   - 34 通道连续录波     (AXI SRAM2, 1 kHz, 环形 1400 样本)
 *
 * chassis.c 只负责: 初始化上下文 -> ChassisDebug_Poll / Apply + 录波采样.
 */
#ifndef CHASSIS_DEBUG_H
#define CHASSIS_DEBUG_H

/* 台架调试/录波总开关 (编译期):
 * 1 = 编译台架单电机/腿长/髋/轮速/LQR 方向测试、34 通道录波, chassis.c 的
 *     调用点保留;
 * 0 = 只保留 USB 命令用的命令结构体, Poll/Apply/录波与 AXI SRAM 里的
 *     190 KB 缓冲全部不编译, chassis.c 里的调用点也被 #if 去掉。
 * 比赛/正式运行置 0。 */
#ifndef CHASSIS_DEBUG_ENABLE
#define CHASSIS_DEBUG_ENABLE 1
#endif

#include <stdint.h>

#include "chassis_def.h"
#include "sensor_snapshot.h"
#include "chassis_estimator.h"
#include "leg_length_ctrl.h"
#include "balance_control.h"
#include "standup_handover.h"
#include "fsm_core.h"
#include "dji_motor.h"
#include "dmmotor.h"

/* ---- 台架单电机力矩调试 ----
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

/* 台架电机角 PD 保持 (固件 1 kHz): P,<电机 0..3=ID1..ID4>,<kp>,<kd>,<ms>,<latch>.
 * latch=1 时锁存当前电机角为参考; 之后重复发送 latch=0 只续期不重锁.
 * 可选尾字段 target,torque_limit,release_target,release_rate 启用限矩及超时
 * 慢速回程 (rad, N·m, rad, rad/s). 回程到位后继续保持, 急停始终优先. */
#define CHASSIS_HOLD_MAGIC 0x484F4C44u
typedef struct
{
    uint32_t magic;
    uint32_t seq;
    uint8_t id;
    uint8_t latch;
    float kp;
    float kd;
    uint32_t timeout_ms;
    float target;       /* 目标电机角 (rad) */
    uint8_t has_target; /* 1=用 target, 0=latch 当前角 */
    float torque_limit; /* <=0 或 >30 使用 30 N·m 上限 */
    float release_target; /* 超时后缓慢返回的电机角 (rad) */
    float release_rate;   /* 超时回程速度 (rad/s), 到位后继续 PD 保持 */
    uint8_t has_release_target;
} ChassisHoldCmd_t;
extern ChassisHoldCmd_t chassis_hold[4];  /* 每个电机一个独立保持通道 */

/* ---- 台架 LQR 方向测试 ----
 * USB 命令 L,<pitch参考deg>,<摆角参考deg>,<ms>
 * 不依赖 FSM/MATURE, 直接用当前状态算 LQR 并小幅输出, 用于验证方向。 */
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

/* ---- 台架腿长闭环调试 ----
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

/* ---- 台架轮子速度环调试 ----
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

/* ---- 台架髋关节(摆角)闭环调试 ----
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

/* ---- 调试模式上下文: chassis.c 初始化时填好, 之后只读 ---- */
typedef struct
{
    SensorRaw_t *raw;
    ChassisEstimator_t *estimator;
    ChassisCtx_t *ctx;
    ChassisDetect_t *detect;
    ChassisVirtualInput_t *virtual_input;
    LegLengthCtrl_t *leg_ctrl;
    BalanceControl_t *balance;
    FsmCore_t *fsm;
    DJIMotorInstance **wheel_motors; /* 2 个指针 */
    DMMotorInstance **leg_motors;    /* 4 个指针 */
    const StandupHandover *handover; /* 交接状态 (录波 alpha) */
} ChassisDebugCtx;

#define CHASSIS_DEBUG_MODE_BENCH      0x01U
#define CHASSIS_DEBUG_MODE_LEGTEST    0x02U
#define CHASSIS_DEBUG_MODE_HIPTEST    0x04U
#define CHASSIS_DEBUG_MODE_WHEELSPEED 0x08U
#define CHASSIS_DEBUG_MODE_LQRTEST    0x10U

/* 初始化 PID/内部状态 (原 chassis.c 的 hiptest_pid_ready 块) */
void ChassisDebug_Init(void);
/* 每拍轮询各调试命令, 返回激活模式位掩码 (CHASSIS_DEBUG_MODE_*) */
uint8_t ChassisDebug_Poll(ChassisDebugCtx *c, float dt);
/* 按激活模式下发调试输出; 内部自行跳过被更高优先级模式占用的项 */
void ChassisDebug_Apply(ChassisDebugCtx *c, uint8_t modes, uint32_t tick);
/* 台架驻车保持: active=0 只复位快照; 返回 1 表示已下发输出 */
uint8_t ChassisDebugParkHold(ChassisDebugCtx *c, uint32_t tick, uint8_t active);

/* ---- 34 通道连续录波 ----
 * 通道布局见 chassis_debug.c 顶部注释。data 位于 AXI SRAM2 的 .diag_log 段,
 * 固件升级/重新编译后地址会变化, 导出时查 ELF 的 dbg_log / dbg_log_n 符号。 */
#define CHASSIS_DEBUG_LOG_CH 34
#define CHASSIS_DEBUG_LOG_N  1400

/* arm 上升沿: 清计数/解冻 (由 chassis.c 调用) */
void ChassisDebugLog_OnArm(void);
/* 每拍采样 (内部从 ctx 组装 34 通道) 并写入环形缓冲。
 * lqr_active: 本拍是否走了 LQR 输出; s_ref_valid: 位置参考是否已锁存。
 * armed/hard_stop 由 chassis.c 传入, 内部按故障条件冻结。 */
void ChassisDebugLog_Tick(const ChassisDebugCtx *c, uint8_t lqr_active,
                          uint8_t s_ref_valid, uint8_t armed, uint8_t hard_stop);


/* ---- RAM 连续遥测录波 (AXI SRAM2 .diag_log 段, 100 Hz 环形 1400 帧) ----
 * 停在任意状态后可直接用 JLink/Ozone 读 chassis_ram_log/meta:
 *   chassis_ram_log_meta.head 为总写入帧数；有效帧数=min(head,1400)，
 *   最新一帧索引=(head-1)%1400，按环形从旧到新解析。
 * 不依赖 USB/RTT，RESET/断电会丢失；arm 上升沿会清 head 重新开始。 */
#define CHASSIS_RAM_LOG_MAGIC   0x434C4F47U /* "CLOG" */
#define CHASSIS_RAM_LOG_SAMPLES 1400U
#define CHASSIS_RAM_LOG_DIV     10U   /* 1 kHz -> 100 Hz, 14 s 历史 */

typedef struct
{
    volatile uint32_t magic;
    volatile uint32_t version;
    volatile uint32_t samples;
    volatile uint32_t div;
    volatile uint32_t head;
} ChassisRamLogMeta;

typedef struct
{
    uint32_t timestamp_ms;
    float s;
    float s_dot;
    float speed_ref;
    float command_speed;
    float position_ref;
    float odom_left;
    float odom_right;
    float raw_wheel_l;
    float raw_wheel_r;
    float wheel_torque_l;
    float wheel_torque_r;
    float balance_u_wl;
    float balance_u_wr;
    float pitch;
    float pitch_ref;
    float pitch_dot;
    float leg_swing_l;
    float leg_swing_r;
    float swing_ref_l;
    float swing_ref_r;
    float leg_len_l;
    float leg_len_r;
    float handover_alpha;
    float speed_err_limit;
    float i_sd;
    float i_thb;
    float track_scale;
    float com_pitch_trim;
    float com_x;
    uint32_t flags;
    uint32_t reserved;
} ChassisRamLogFrame;

extern ChassisRamLogMeta chassis_ram_log_meta;
extern volatile ChassisRamLogFrame chassis_ram_log[CHASSIS_RAM_LOG_SAMPLES];

#endif /* CHASSIS_DEBUG_H */
