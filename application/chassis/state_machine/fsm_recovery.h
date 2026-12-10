/**
 * @file fsm_recovery.h
 * @brief 第三层: Recovery (倒地恢复 / 起身) 子状态机 (PDF 13.6)
 *
 * 默认使用台架起身序列。可选地面恢复仍在仿真开发中，尚不支持任意倒姿。
 * 顶层 FSM 在 CHASSIS_MODE_RECOVERY 下调度本模块。
 *
 * 阶段:
 *   ALIGN  : 两腿摆角/腿长拉对称, 保持入口竖直高度, 摆角 PD + 轻力
 *   RAISE  : 竖直高度斜坡到 0.190 m, 重力前馈 + 突破推力 + 伸展助力
 *   HOLD   : CHASSIS_LQR_ENABLE=0 的调试保持 (LEG_NOMINAL)
 *   DONE   : 交接已启动, 下一拍 FsmCore 切回 MATURE, LQR 缓交接管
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
    FSM_RECOVERY_FALL_SWING,
    FSM_RECOVERY_FALL_LQR_CAPTURE, /* 原 DRAW_BACK 编号，保持调试值兼容 */
    FSM_RECOVERY_FALL_RETURN,
    FSM_RECOVERY_FALL_DRAW_BACK
} FsmRecoveryPhase_e;

/* chassis.c 在初始化时绑定一次; 所有指针指向 chassis 全局上下文。 */
typedef struct
{
    const SensorRaw_t *raw;                 /* IMU roll/gyro、轮速 */
    const ChassisEstimator_t *estimator;    /* 关节/支撑力 */
    ChassisCtx_t *ctx;                      /* state/ref/input */
    const ChassisDetect_t *detect;          /* 触地/故障 */
    const StandupHandoverObservation *observation; /* 交接观测量 */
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
    float fall_swing[CHASSIS_LEG_NUM];  /* 本阶段摆角目标 */
    int8_t sweep_dir;                   /* 翻身扫掠方向 */
    uint16_t over_cnt;                  /* a_z 惩罚计数 (式 122) */
    float stuck_timer[CHASSIS_LEG_NUM]; /* 卡死计时 */
    uint8_t stuck[CHASSIS_LEG_NUM];
    uint8_t swing_escape[CHASSIS_LEG_NUM]; /* 摆腿卡死两段脱困 */
    float phase_timer;

    /* 入口姿态快照与抬升参考 */
    float start_len[CHASSIS_LEG_NUM];
    float h0[CHASSIS_LEG_NUM];
    float h0_sym;
    float h_ref[CHASSIS_LEG_NUM];
    float len_ref[CHASSIS_LEG_NUM];
    float ff_scale;
    uint32_t t0;
    uint16_t stable_cnt;
    uint8_t swing_ok;
    float break_scale;
    uint8_t break_moving;
    float len_rate_f[CHASSIS_LEG_NUM];
    float m_theta[CHASSIS_LEG_NUM];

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
