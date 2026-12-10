/**
 * @file fsm_step.h
 * @brief 第三层: Onestep/Twostep 上台阶子状态机 (PDF 13.10)
 *
 * 阶段: Init -> Motion1(后摆收腿) -> Motion2(竖直收腿) -> Return。
 * 轮矩全程为零; 腿摆角用带重力前馈的 PD 跟踪目标, 腿长用 LegLengthCtrl。
 * 文档的机构角在本车用虚拟腿摆角表示 (0 = 竖直, 正 = 向后摆)。
 */
#ifndef CHASSIS_FSM_STEP_H
#define CHASSIS_FSM_STEP_H

#include "chassis_def.h"
#include "sensor_snapshot.h"
#include "chassis_estimator.h"
#include "leg_length_ctrl.h"

typedef enum
{
    FSM_STEP_INIT = 0,
    FSM_STEP_MOTION1,
    FSM_STEP_MOTION2,
    FSM_STEP_RETURN
} FsmStepPhase_e;

typedef struct
{
    const SensorRaw_t *raw;
    const ChassisEstimator_t *estimator;
    ChassisCtx_t *ctx;
    const ChassisDetect_t *detect;
    LegLengthCtrl_t *leg_ctrl;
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
    uint8_t output_valid;
} FsmStep_t;

/* 文档 13.10 的动作参数 (虚拟腿约定) */
#define FSM_STEP_LEN_MID      0.230f  /* Motion1 伸到的腿长 m */
#define FSM_STEP_SWING_RAD    0.45f   /* Motion1 后摆角 rad (约 26°) */
#define FSM_STEP_SWING_RATE   5.24f   /* 300°/s */
#define FSM_STEP_LEN_RATE     1.80f   /* m/s */
#define FSM_STEP_SWING_TOL    0.349f  /* 20° */
#define FSM_STEP_VERTICAL_TOL 0.262f  /* 15° */

void FsmStep_Bind(FsmStep_t *s, const FsmStepIo *io);
void FsmStep_Enter(FsmStep_t *s, ChassisCtx_t *ctx, ChassisStepType_e type);
int FsmStep_Step(FsmStep_t *s, ChassisCtx_t *ctx,
                 const ChassisDetect_t *detect, float dt);

#endif /* CHASSIS_FSM_STEP_H */
