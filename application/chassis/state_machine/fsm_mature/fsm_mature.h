/**
 * @file fsm_mature.h
 * @brief 第三层: Mature (稳态平衡) 子状态机 (PDF 13.7)
 *
 * 2026-12-10: 原 chassis.c 的 LQR 平衡步移入本状态机:
 *   位置/姿态参考 -> 交接高度 -> 腿长支撑 -> LQR/交接 blend/输出约束。
 * 硬件访问通过 FsmMatureIo (chassis.c 初始化时绑定); LQR 输出写入
 * io.virtual_input, OutputMap 与电机下发仍由 chassis.c 执行。
 */
#ifndef CHASSIS_FSM_MATURE_H
#define CHASSIS_FSM_MATURE_H

#include "chassis_def.h"
#include "sensor_snapshot.h"
#include "chassis_estimator.h"
#include "leg_length_ctrl.h"
#include "balance_control.h"
#include "standup_handover.h"
#include "swing_feedforward.h"
#include "anti_flip.h"

typedef enum
{
    FSM_MATURE_INIT = 0,
    FSM_MATURE_CTRL
} FsmMaturePhase_e;

/* chassis.c 在 ChassisInit 绑定一次, 每拍更新 armed/tick。 */
typedef struct
{
    const SensorRaw_t *raw;                 /* IMU/轮速 */
    ChassisEstimator_t *estimator;          /* 关节/支撑力，Init 重设纵向原点 */
    ChassisCtx_t *ctx;                      /* state/ref/detect */
    const ChassisDetect_t *detect;          /* 触地/故障 */
    LegLengthCtrl_t *leg_ctrl;              /* 腿长环 */
    BalanceControl_t *balance;              /* LQR 控制器 */
    ChassisVirtualInput_t *virtual_input;   /* LQR 输出 (chassis 下发) */
    StandupHandover *handover;              /* 交接状态 */
    const StandupHandoverObservation *observation; /* 交接观测量 */
    uint8_t *hard_stop;                     /* 速度保护硬停锁存 */
    const uint8_t *recovery_completed;      /* 起身完成 (调试路径无交接) */
    volatile float *dbg_v_ground;           /* Ozone 观测量 */
    volatile float *dbg_v_body;
    const uint16_t *leg_target_mm; /* 遥控 LS 手动腿长目标 (mm, 0=不覆盖), 可空 */
    uint32_t tick;                          /* 1 kHz 节拍 (500 Hz 分频) */
    uint8_t armed;                          /* arm + 状态有效 */
} FsmMatureIo;

typedef struct
{
    FsmMatureIo io; /* 由 chassis.c 绑定 */

    FsmMaturePhase_e phase;
    float time;

    /* 位置参考锁存 (原 chassis.c 的 bal) */
    float s_ref;
    uint8_t s_ref_valid;

    /* 姿态参考缓交 (原 chassis.c 的 lqr_ref / theta_trim) */
    float swing_slew[CHASSIS_LEG_NUM];
    uint8_t swing_slew_init;
    float pitch_slew;
    uint8_t pitch_slew_init;
    float theta_trim;

    /* 交接速度门控与 MATURE 滚转环积分 */
    uint8_t handover_started_prev;
    uint16_t handover_soft_cnt;
    float roll_integral;
    float roll_off; /* 限速后的横滚差动腿长偏置 (m), 防小陀螺/转向时突跳 */
    float load_center_trim; /* 横向载荷居中慢配平 (m), 仅小陀螺, 限幅防腿长差过大 */
    uint16_t land_tick; /* 落地缓冲剩余拍数 (文档 13.7(3), 300 ms) */
    uint8_t is_landing; /* Flight/Jump 返回后的落地缓冲标志 */

    /* 15.2 摆腿前馈 / 15.5 高度调度 / 13.13 防翻 / 15.4 大摆角降权 */
    SwingFeedforward_t swing_ff;
    AntiFlip_t anti_flip;
    float speed_shaped;   /* 整形后的速度参考 */
    float speed_acceleration; /* 正常轨迹加速度，限制换向/松杆的突变 */
    float theta_ffd;      /* 摆角前馈 */
    float theta_ffd_dot;
    float yaw_rate_prev;  /* 上一拍偏航角速度参考 (求角加速度) */
    float swing_derate;   /* 大摆角降权系数 (1=不降) */
    uint8_t shaped_init;

    /* 打滑降额系数: 只作用于轮矩位置/速度跟踪项, 姿态恢复项满权限。
     * 由 estimator->trust 映射, 下限 LQR_SLIP_TRACK_MIN_SCALE,
     * 仅在 Mature 双轮承重且滑移观测已热身时启用, 其余情况复位 1。 */
    float slip_track_gain;

    /* 零速度指令下单向持续加速保护 (仅非小陀螺) */
    float s_dot_prev;
    float s_dot_accel_f;
    float runaway_time;

    uint8_t output_valid; /* 本拍 virtual_input 已由 LQR 算好 */
} FsmMature_t;

/* 绑定硬件上下文 (FsmCore_Init 之后调用) */
void FsmMature_Bind(FsmMature_t *m, const FsmMatureIo *io);

/* 进入 MATURE: 锁存参考, 复位相位 */
void FsmMature_Enter(FsmMature_t *m, ChassisCtx_t *ctx);

/* 起身/重新 arm: 清位置锁存、缓交标志、积分与速度门控 */
void FsmMature_Reset(FsmMature_t *m);

/* 1 kHz: 推进平衡步; 输出写入 io.virtual_input 并置 output_valid */
void FsmMature_Step(FsmMature_t *m, ChassisCtx_t *ctx,
                    const ChassisDetect_t *detect, float dt);

#endif /* CHASSIS_FSM_MATURE_H */
