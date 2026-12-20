/**
 * @file fsm_jump.h
 * @brief 第三层: Jump (主动跳跃) 子状态机 (PDF 13.8)
 *
 * Init -> PreCompress(压腿+LQR平衡) -> Jump(开环关节力矩起跳 + m_jump LQR)
 *      -> Recovery(空中收腿) -> Air(Flight 式空中调姿/落地伸腿) -> Return
 */
#ifndef CHASSIS_FSM_JUMP_H
#define CHASSIS_FSM_JUMP_H

#include "chassis_def.h"
#include "chassis_config.h"
#include "sensor_snapshot.h"
#include "chassis_estimator.h"
#include "leg_length_ctrl.h"
#include "balance_control.h"

typedef enum
{
    FSM_JUMP_INIT = 0,
    FSM_JUMP_PRECOMPRESS,
    FSM_JUMP_JUMP,
    FSM_JUMP_RECOVERY,
    FSM_JUMP_AIR,
    FSM_JUMP_RETURN
} FsmJumpPhase_e;

typedef struct
{
    const SensorRaw_t *raw;
    const ChassisEstimator_t *estimator;
    ChassisCtx_t *ctx;
    const ChassisDetect_t *detect;
    LegLengthCtrl_t *leg_ctrl;
    BalanceControl_t *balance;
    ChassisVirtualInput_t *virtual_input;
    uint32_t tick;
    uint8_t armed;
} FsmJumpIo;

typedef struct
{
    FsmJumpIo io;
    FsmJumpPhase_e phase;
    float time;
    float ds;
    float speed_cmd;
    float land_time;
    uint8_t confirm_cnt;
    uint8_t output_valid;
    uint8_t joint_tau_valid;
    float joint_tau[4]; /* active 顺序 [thigh_R, rocker_R, thigh_L, rocker_L] */
} FsmJump_t;

/* 基础跳跃参数 (MuJoCo 标定) */
#define FSM_JUMP_PRECOMPRESS_LEN 0.105f
#define FSM_JUMP_TAU_NM          20.0f  /* 参考文档 JumpStep 关节力矩幅值 */
#define FSM_JUMP_FORCE_N         100.0f  /* 开环电机虚拟腿推力 (弹簧另释放) */
#define FSM_JUMP_FORCE_MAX_N     250.0f
#define FSM_JUMP_SYNC_GAIN       1500.0f /* N/m, 左右腿长差同步 */
#define FSM_JUMP_LEN_DONE        0.300f
#define FSM_JUMP_MAX_TIME        0.32f
#define FSM_JUMP_RECOVERY_LEN    0.105f
#define FSM_JUMP_RECOVERY_RATE   2.50f
#define FSM_JUMP_RECOVERY_T      0.20f
#define FSM_JUMP_AIR_LEN         0.135f  /* 空中准备落地腿长 m */
#define FSM_JUMP_PUSH_MARGIN_M   0.030f
#define FSM_JUMP_LAND_CONFIRM_S  0.020f

void FsmJump_Bind(FsmJump_t *j, const FsmJumpIo *io);
void FsmJump_Enter(FsmJump_t *j, ChassisCtx_t *ctx);
int FsmJump_Step(FsmJump_t *j, ChassisCtx_t *ctx,
                 const ChassisDetect_t *detect, float dt);

#endif /* CHASSIS_FSM_JUMP_H */
