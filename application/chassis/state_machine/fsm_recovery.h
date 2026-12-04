/**
 * @file fsm_recovery.h
 * @brief 第三层: Recovery (倒地恢复) 子状态机 (PDF 13.6)
 *
 * 当前只实现阶段/计时/退出骨架; TurnOver/Swing/DrawBack 的具体参考
 * 与控制待动作层接入。
 */
#ifndef CHASSIS_FSM_RECOVERY_H
#define CHASSIS_FSM_RECOVERY_H

#include "chassis_def.h"
#include "chassis_config.h"

typedef enum
{
    FSM_RECOVERY_INIT = 0,
    FSM_RECOVERY_TURN_OVER,
    FSM_RECOVERY_YAW_FRONT,
    FSM_RECOVERY_SWING,
    FSM_RECOVERY_DRAW_BACK,
    FSM_RECOVERY_RETURN
} FsmRecoveryPhase_e;

typedef struct
{
    FsmRecoveryPhase_e phase;
    float time;
    float total_time;
} FsmRecovery_t;

void FsmRecovery_Enter(FsmRecovery_t *r, ChassisCtx_t *ctx);
int FsmRecovery_Step(FsmRecovery_t *r, ChassisCtx_t *ctx,
                     const ChassisDetect_t *detect, float dt);

#endif /* CHASSIS_FSM_RECOVERY_H */
