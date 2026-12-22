/**
 * @file fsm_recovery.h
 * @brief 第三层: Recovery (倒地恢复 / 起身) 子状态机 (PDF 13.6)
 *
 * 起身路径由 CHASSIS_RECOVERY_FALL_SEQ 选择，地面恢复尚不支持任意倒姿。
 * 顶层 FSM 在 CHASSIS_MODE_RECOVERY 下调度本模块。
 *
 * 阶段:
 *   ALIGN  : 两腿摆角/腿长拉对称, 保持入口竖直高度, 摆角 PD + 轻力
 *   RAISE  : 竖直高度斜坡到 0.190 m, 重力前馈 + 突破推力 + 伸展助力
 *   HOLD   : CHASSIS_LQR_ENABLE=0 的调试保持 (LEG_NOMINAL)
 *   RETURN : 当拍复位纵向状态/KF、同步平均腿长和姿态参考，完成后切 MATURE
 *   DONE   : 交接已启动, FsmCore 同拍切回 MATURE, LQR 缓交接管
 */
#ifndef CHASSIS_FSM_RECOVERY_H
#define CHASSIS_FSM_RECOVERY_H

#include "chassis_def.h"
#include "chassis_config.h"
#include "sensor_snapshot.h"
#include "chassis_estimator.h"
#include "leg_length_ctrl.h"
#include "balance_control.h"
#include "standup_handover.h"

typedef enum
{
    FSM_RECOVERY_IDLE = 0, /* 未绑定/未进入 */
    FSM_RECOVERY_ALIGN,    /* 摆正: 两腿对称, 保持入口竖直高度 */
    FSM_RECOVERY_RAISE,    /* 抬升: 竖直高度斜坡, 等待承重交接 */
    FSM_RECOVERY_HOLD,     /* 调试: LQR 关闭时保持 LEG_NOMINAL */
    FSM_RECOVERY_DONE,     /* 交接已启动, 返回 MATURE */
    /* 文档 13.6 倒地翻身序列 */
    FSM_RECOVERY_FALL_INIT,
    FSM_RECOVERY_FALL_TURN_OVER,
    FSM_RECOVERY_FALL_YAW_FRONT,
    FSM_RECOVERY_FALL_SWING,       /* 摆腿到起立预备角 (后摆 80°, l_max) */
    FSM_RECOVERY_FALL_LQR_CAPTURE, /* 保留历史录波编号 9，当前无执行路径 */
    FSM_RECOVERY_FALL_RETURN,      /* 当拍执行交接复位，不插入额外等待 */
    FSM_RECOVERY_FALL_DRAW_BACK
} FsmRecoveryPhase_e;

/* chassis.c 在初始化时绑定一次; 所有指针指向 chassis 全局上下文。 */
typedef struct
{
    const SensorRaw_t *raw;                 /* IMU roll/gyro、轮速 */
    ChassisEstimator_t *estimator;          /* 关节/支撑力；Return 复位纵向估计 */
    ChassisCtx_t *ctx;                      /* state/ref/input */
    const ChassisDetect_t *detect;          /* 触地/故障 */
    const uint8_t *gimbal_yaw_aligned;      /* 0x313 YAW_ALIGNED: 云台已对齐朝前/后
                                             * (NULL = 无云台通信/host 仿真, 直接通过) */
    StandupHandoverObservation *observation; /* Return 同步速度/位姿观测 */
    StandupHandover *handover;              /* 交接状态 (LQR 继续使用) */
    LegLengthCtrl_t *leg_ctrl;              /* 腿长环 */
    BalanceControl_t *balance;              /* LQR (清积分用) */
    uint8_t *hard_stop;                     /* 起身安全硬停锁存 */
    uint32_t now_ms;                        /* HAL_GetTick() */
    uint32_t tick;                          /* 1 kHz 节拍 */
    uint8_t armed;                          /* 允许输出 (arm + 状态有效) */
} FsmRecoveryIo;

typedef struct
{
    FsmRecoveryIo io; /* 由 chassis.c 绑定 */

    FsmRecoveryPhase_e phase;
    float time, total_time;
    uint8_t active;       /* 执行起身/保持输出 */
    uint8_t armed_prev;   /* 上一拍 armed, 用于首次 arm 重置 t0 */
    uint8_t completed;    /* 本拍完成交接 (FsmCore 切回 MATURE) */
    uint8_t output_valid; /* 本拍已算出 ctx->input, chassis.c 可下发 */
    uint8_t run_started;  /* 首次允许输出时锁存位姿和起身计时 */
    uint8_t seq_fall;     /* 使用实验性地面恢复 */

    /* 倒地翻身状态 */
    float fall_swing[CHASSIS_LEG_NUM];  /* 翻身时共用同一相位；回摆时各自限速 */
    float swing_target[CHASSIS_LEG_NUM];/* Swing 目标角(展开到越过车顶的连续分支) */
    float fall_swing_integ[CHASSIS_LEG_NUM]; /* DrawBack 摆角积分 (rad·s) */
    int8_t sweep_dir;                   /* 翻身扫掠方向 */
    float sweep_accum;                  /* 当前方向累计扫过的角度 (rad) */
    uint8_t draw_stage;                 /* DrawBack 0=摆到位 1=转pitch 2=收短腿 */
    uint8_t swing_stuck[CHASSIS_LEG_NUM];  /* Swing 单腿卡死标志 (600ms) */
    uint8_t swing_escape[CHASSIS_LEG_NUM]; /* Swing 脱困: 0正常 1BackToVertical 2ToFinal */
    float stuck_timer[CHASSIS_LEG_NUM]; /* 卡死计时 */
    float no_contact_timer;             /* 翻身时腿未接触地面的计时 */
    float phase_timer;
    float draw_time; /* DrawBack 进入后的时间, 用于输出软启动 */
    volatile uint8_t fall_stop_reason;  /* 1..10 硬停原因 (USB/RTOS 诊断), 0=无 */
    /* TURN_OVER 关节位置环输出 (active 顺序 [thigh_R, rocker_R, thigh_L, rocker_L]) */
    volatile float joint_tau[4];
    volatile uint8_t joint_tau_valid;
    volatile uint32_t exit_bits; /* DrawBack 交接门位图 (USB 诊断) */
    float joint_integ[4]; /* 关节位置环积分, 消除承重下的稳态误差 */
    float joint_rate_f[4]; /* 关节速率 20ms 低通 (D 项用, DM 反馈 500Hz) */
    uint8_t support_latched; /* 进入正立承重时锁存腿摆参考 */
    /* 倒地恢复专用的 40 ms 一阶低通速率 (与 leg_length_ctrl 同一滤波常数):
     * DM 力矩环 + CAN 延迟下, 直接用原始编码器速率做阻尼会形成高频极限环。 */
    float fall_len_rate_f[CHASSIS_LEG_NUM];
    float fall_swing_rate_f[CHASSIS_LEG_NUM];

    /* 高频振荡周期测量 (USB 上报): swing_rate 过零 → 全周期 µs */
    uint64_t osc_last_us[CHASSIS_LEG_NUM];
    volatile uint32_t osc_period_us[CHASSIS_LEG_NUM];
    int8_t osc_state[CHASSIS_LEG_NUM];

    /* 入口姿态快照与抬升参考 */
    float start_len[CHASSIS_LEG_NUM];
    float h0[CHASSIS_LEG_NUM];
    float h0_sym;
    float h_ref[CHASSIS_LEG_NUM];
    float len_ref[CHASSIS_LEG_NUM];
    float ff_scale;
    float roll_off; /* DrawBack 横滚差动腿长偏置 m */
    uint32_t t0;
    uint16_t stable_cnt;
    uint16_t over_cnt;   /* 文档式(122) 翻身惩罚计数 */
    uint8_t swing_ok;
    float break_scale;
    uint8_t break_moving;
    float len_rate_f[CHASSIS_LEG_NUM];
    float m_theta[CHASSIS_LEG_NUM];

    /* 恢复速度保护滤波状态 (2026-12-15): 长腿大摆角时腿运动学微分
     * 会污染 WheelOdometry 的 s_dot; 保护用 30ms 低通的轮速地速和
     * 限幅后的 s_dot, 避免瞬时假速度触发硬停。 */
    float guard_wheel_f, guard_sdot_f;

    /* 观测量 (chassis.c 每拍发布到 chassis_dbg, Ozone 可读) */
    volatile float v_ground, v_body, w_l, w_r, len_max;
} FsmRecovery_t;

/* 绑定硬件上下文; 可在 FsmCore_Init 之后调用 */
void FsmRecovery_Bind(FsmRecovery_t *r, const FsmRecoveryIo *io);

/* 进入恢复: 锁存入口姿态、复位交接与腿长环 */
void FsmRecovery_Enter(FsmRecovery_t *r, ChassisCtx_t *ctx);

/* 1 kHz: 推进恢复/起身; 返回 1 表示交接完成, 应切回 MATURE */
int FsmRecovery_Step(FsmRecovery_t *r, ChassisCtx_t *ctx,
                     const ChassisDetect_t *detect, float dt);

#endif /* CHASSIS_FSM_RECOVERY_H */
