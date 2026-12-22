/**
 * @file fsm_step.h
 * @brief 第三层: Onestep/Twostep 上台阶子状态机 (PDF 13.10 适配 20 cm 台阶)
 *
 * 阶段: Init -> Backoff -> SettlePre -> Lift -> Advance -> Motion1 ->
 *       Hook1 -> Hook2 -> Settle -> Return。
 *
 * 20 cm 台阶对当前底盘几何需要先整车抬升越过台阶顶面: 检测挡住后退开、
 * 伸腿抬升、高位前进到轮子抵住立面, 再后摆把车身移到台阶上方、收腿抬轮、
 * 轮矩辅助把轮子翻上顶面, 最后全 LQR 平衡落稳并交回 Mature。
 * 文档 13.10 的 Motion1 后摆+定长 / Motion2 收腿在这里拆成可闭环的
 * Motion1/Hook1/Hook2/Settle; 轮矩不再全程为零 (用于平衡/后退/翻轮)。
 */
#ifndef CHASSIS_FSM_STEP_H
#define CHASSIS_FSM_STEP_H

#include "chassis_def.h"
#include "sensor_snapshot.h"
#include "chassis_estimator.h"
#include "leg_length_ctrl.h"
#include "balance_control.h"

typedef enum
{
    FSM_STEP_INIT = 0,
    FSM_STEP_BACKOFF,   /* 触发后先退开, 避免车头抵住立面被卡住 */
    FSM_STEP_SETTLE_PRE,/* 后退后回稳 */
    FSM_STEP_LIFT,      /* 伸腿抬升车体越过台阶顶面 */
    FSM_STEP_ADVANCE,   /* 高位前进到轮子抵住台阶立面 */
    FSM_STEP_MOTION1,   /* 后摆, 把车身推进到台阶上方 */
    FSM_STEP_HOOK1,     /* 收腿抬轮 (全 LQR, 去重力前馈) */
    FSM_STEP_HOOK2,     /* 轮矩辅助把轮子翻上台阶顶面 */
    FSM_STEP_SETTLE,    /* 台阶上全 LQR 平衡落稳 */
    FSM_STEP_RETURN
} FsmStepPhase_e;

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
} FsmStepIo;

typedef struct
{
    FsmStepIo io;
    FsmStepPhase_e phase;
    ChassisStepType_e type;
    float time;
    float ds;        /* 位置偏差, Return 交回 Mature */
    float speed_cmd;
    float start_s;
    float hold_len;  /* 触发时锁存的当前腿长 */
    float stall_t;   /* Advance 撞停确认累计 */
    float hook_s;    /* Hook2 起始位置, 用轮子转动+车体前进判断是否上顶 */
    float climb_t;   /* Hook2 车体确实前进的连续时间 */
    float ready_t;   /* Settle 返回条件连续满足时间 */
    uint8_t climbed; /* 轮子转且车体前移, 已蹭上台阶顶 */
    uint8_t output_valid;
} FsmStep_t;

/* 基础动作参数 (MuJoCo 20 cm 台阶标定) */
#define FSM_STEP_LIFT_LEN      0.320f
#define FSM_STEP_ADVANCE_LEN   0.300f
#define FSM_STEP_ADVANCE_V     0.250f
#define FSM_STEP_MOTION1_SWING 0.400f
#define FSM_STEP_HOOK1_LEN     0.100f
#define FSM_STEP_HOOK1_SWING   0.0f
#define FSM_STEP_HOOK2_LEN     0.11f
#define FSM_STEP_HOOK2_SWING  0.0f
#define FSM_STEP_HOOK2_WHEEL   0.8f
#define FSM_STEP_SETTLE_LEN    0.125f
#define FSM_STEP_SWING_RATE    3.00f
#define FSM_STEP_LEN_RATE      1.20f

/* 阶段时长 (秒) */
#define FSM_STEP_BACKOFF_T     0.700f
#define FSM_STEP_SETTLEPRE_T   0.300f
#define FSM_STEP_LIFT_T        0.900f
#define FSM_STEP_ADVANCE_T     3.500f
#define FSM_STEP_MOTION1_T     0.500f
#define FSM_STEP_HOOK1_T       0.500f
#define FSM_STEP_HOOK2_T       0.450f
#define FSM_STEP_SETTLE_T      0.250f
#define FSM_STEP_BACKOFF_V    -0.20f
#define FSM_STEP_BACKOFF_PITCH -0.30f

void FsmStep_Bind(FsmStep_t *s, const FsmStepIo *io);
void FsmStep_Enter(FsmStep_t *s, ChassisCtx_t *ctx, ChassisStepType_e type);
int FsmStep_Step(FsmStep_t *s, ChassisCtx_t *ctx,
                 const ChassisDetect_t *detect, float dt);

#endif /* CHASSIS_FSM_STEP_H */
