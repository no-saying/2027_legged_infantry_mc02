/**
 * @file fsm_mature.h
 * @brief 第三层: Mature (稳态平衡) 子状态机 (PDF 13.7)
 */
#ifndef CHASSIS_FSM_MATURE_H
#define CHASSIS_FSM_MATURE_H

#include "chassis_def.h"

typedef enum
{
    FSM_MATURE_INIT = 0,
    FSM_MATURE_CTRL
} FsmMaturePhase_e;

typedef struct
{
    FsmMaturePhase_e phase;
    float time;
} FsmMature_t;

void FsmMature_Enter(FsmMature_t *m, ChassisCtx_t *ctx);
void FsmMature_Step(FsmMature_t *m, ChassisCtx_t *ctx,
                    const ChassisDetect_t *detect, float dt);

#endif /* CHASSIS_FSM_MATURE_H */
