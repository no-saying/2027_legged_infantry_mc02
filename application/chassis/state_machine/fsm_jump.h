/**
 * @file fsm_jump.h
 * @brief 第三层: Jump (主动跳跃) 子状态机 (PDF 13.8)
 *
 * 当前只实现阶段/计时/参考占位; 开环起跳力矩、PreCompress 收腿 PID
 * 等控制细节待控制层接入。
 */
#ifndef CHASSIS_FSM_JUMP_H
#define CHASSIS_FSM_JUMP_H

#include "chassis_def.h"
#include "chassis_config.h"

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
    FsmJumpPhase_e phase;
    float time;
    float ds; /* 返回 Mature 时保留的位置差；起跳力矩仍未实现 */
} FsmJump_t;

void FsmJump_Enter(FsmJump_t *j, ChassisCtx_t *ctx);
int FsmJump_Step(FsmJump_t *j, ChassisCtx_t *ctx,
                 const ChassisDetect_t *detect, float dt);

#endif /* CHASSIS_FSM_JUMP_H */
