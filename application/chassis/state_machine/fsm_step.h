/**
 * @file fsm_step.h
 * @brief 第三层: Onestep/Twostep 上台阶子状态机 (PDF 13.10)
 */
#ifndef CHASSIS_FSM_STEP_H
#define CHASSIS_FSM_STEP_H

#include "chassis_def.h"
#include "chassis_config.h"

typedef enum
{
    FSM_STEP_INIT = 0,
    FSM_STEP_MOTION1,
    FSM_STEP_MOTION2,
    FSM_STEP_RETURN
} FsmStepPhase_e;

typedef struct
{
    FsmStepPhase_e phase;
    ChassisStepType_e type;
    float time;
} FsmStep_t;

void FsmStep_Enter(FsmStep_t *s, ChassisCtx_t *ctx, ChassisStepType_e type);
int FsmStep_Step(FsmStep_t *s, ChassisCtx_t *ctx,
                 const ChassisDetect_t *detect, float dt);

#endif /* CHASSIS_FSM_STEP_H */
