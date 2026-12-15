/**
 * @file fsm_jump.c
 * @brief Jump 子状态机 (阶段/计时骨架)
 */
#include "fsm_jump.h"
#include <math.h>

#define MASK_JUMP   0x3FCU
#define MASK_MATURE 0x3FFU

void FsmJump_Enter(FsmJump_t *j, ChassisCtx_t *ctx)
{
    if (j == 0)
        return;
    j->phase = FSM_JUMP_INIT;
    j->time = 0.0f;
    j->ds = 0.0f;
    if (ctx != 0)
    {
        float ds = ctx->ref.position_ref - ctx->state.s;
        j->ds = isfinite(ds) ? fmaxf(-0.8f, fminf(0.8f, ds)) : 0.0f;
        ctx->ref.gain_mask = MASK_JUMP;
    }
}

int FsmJump_Step(FsmJump_t *j, ChassisCtx_t *ctx,
                 const ChassisDetect_t *detect, float dt)
{
    if (j == 0 || ctx == 0)
        return 1;
    if (dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    j->time += dt;

    switch (j->phase)
    {
    case FSM_JUMP_INIT:
        ctx->ref.gain_mask = MASK_JUMP;
        j->phase = FSM_JUMP_PRECOMPRESS;
        j->time = 0.0f;
        break;

    case FSM_JUMP_PRECOMPRESS:
        /* TODO: 腿长参考压到最短, 保持 Mature 式 LQR 平衡 */
        ctx->ref.leg_len[0] = 0.10f;
        ctx->ref.leg_len[1] = 0.10f;
        if (j->time >= 0.2f)
        {
            j->phase = FSM_JUMP_JUMP;
            j->time = 0.0f;
        }
        break;

    case FSM_JUMP_JUMP:
        /* TODO: 开环关节力矩起跳 (τjump) */
        if (j->time >= 0.20f)
        {
            j->phase = FSM_JUMP_RECOVERY;
            j->time = 0.0f;
        }
        break;

    case FSM_JUMP_RECOVERY:
        /* 空中收腿 */
        ctx->ref.leg_len[0] = 0.105f;
        ctx->ref.leg_len[1] = 0.105f;
        if (j->time >= 0.20f)
        {
            j->phase = FSM_JUMP_AIR;
            j->time = 0.0f;
        }
        break;

    case FSM_JUMP_AIR:
        ctx->ref.gain_mask = 0x0F0U;
        if ((detect != 0 && detect->on_ground[0] && detect->on_ground[1]) ||
            j->time * 1000.0f >= (float)CFG_TIMEOUT_JUMP_MS)
        {
            j->phase = FSM_JUMP_RETURN;
            j->time = 0.0f;
        }
        break;

    case FSM_JUMP_RETURN:
        ctx->ref.leg_swing[0] = ctx->state.theta_l[0];
        ctx->ref.leg_swing[1] = ctx->state.theta_l[1];
        ctx->ref.pitch = ctx->state.theta_b;
        ctx->ref.position_ref = ctx->state.s + j->ds;
        ctx->ref.gain_mask = MASK_MATURE;
        return 1;

    default:
        break;
    }
    return 0;
}
