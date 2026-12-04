/**
 * @file fsm_step.c
 * @brief 上台阶子状态机 (阶段/计时骨架)
 */
#include "fsm_step.h"

#define MASK_MATURE 0x3FFU

void FsmStep_Enter(FsmStep_t *s, ChassisCtx_t *ctx, ChassisStepType_e type)
{
    if (s == 0)
        return;
    s->phase = FSM_STEP_INIT;
    s->type = type;
    s->time = 0.0f;
    if (ctx != 0)
        ctx->ref.gain_mask = MASK_MATURE;
}

int FsmStep_Step(FsmStep_t *s, ChassisCtx_t *ctx,
                 const ChassisDetect_t *detect, float dt)
{
    (void)detect;
    if (s == 0 || ctx == 0)
        return 1;
    if (dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    s->time += dt;

    switch (s->phase)
    {
    case FSM_STEP_INIT:
        s->phase = FSM_STEP_MOTION1;
        s->time = 0.0f;
        break;

    case FSM_STEP_MOTION1:
        /* 后摆收腿: TODO 按 PDF 13.10 写入摆角/腿长参考 */
        if (s->time >= 0.5f)
        {
            s->phase = FSM_STEP_MOTION2;
            s->time = 0.0f;
        }
        break;

    case FSM_STEP_MOTION2:
        /* 收腿站起 */
        if (s->time >= 0.5f)
        {
            s->phase = FSM_STEP_RETURN;
            s->time = 0.0f;
        }
        break;

    case FSM_STEP_RETURN:
        ctx->ref.leg_swing[0] = ctx->state.theta_l[0];
        ctx->ref.leg_swing[1] = ctx->state.theta_l[1];
        ctx->ref.pitch = ctx->state.theta_b;
        ctx->ref.gain_mask = MASK_MATURE;
        return 1;

    default:
        break;
    }
    return 0;
}
