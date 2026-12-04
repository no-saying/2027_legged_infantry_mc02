/**
 * @file fsm_mature.c
 * @brief Mature 子状态机
 */
#include "fsm_mature.h"

#define MASK_MATURE 0x3FFU
#define MASK_WARN   0x3F2U
#define MASK_LAND   0x3FEU

void FsmMature_Enter(FsmMature_t *m, ChassisCtx_t *ctx)
{
    if (m == 0)
        return;
    m->phase = FSM_MATURE_INIT;
    m->time = 0.0f;
    if (ctx != 0)
    {
        ctx->ref.gain_mask = 0x3FFU;
        ctx->ref.position_ref = ctx->state.s;
        ctx->ref.yaw_ref = ctx->state.phi;
        ctx->ref.speed_ref = 0.0f;
    }
}

void FsmMature_Step(FsmMature_t *m, ChassisCtx_t *ctx,
                    const ChassisDetect_t *detect, float dt)
{
    int i;

    if (m == 0 || ctx == 0)
        return;
    if (dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    m->time += dt;

    if (m->phase == FSM_MATURE_INIT)
    {
        /* 参考同步到当前实际值, 避免切换瞬间跳变 */
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            /* 参考层未接入: 保持当前腿长/摆角 */
            ctx->ref.leg_len[i] = (ctx->sensor.leg_len[i] > 0.10f) ?
                                  ctx->sensor.leg_len[i] : 0.25f;
            ctx->ref.leg_len_dot[i] = 0.0f;
            ctx->ref.leg_swing[i] = ctx->state.theta_l[i];
            ctx->ref.leg_swing_dot[i] = ctx->state.theta_l_dot[i];
        }
        ctx->ref.pitch = ctx->state.theta_b;
        ctx->ref.pitch_dot = ctx->state.theta_b_dot;
        ctx->ref.speed_ref = 0.0f;
        ctx->ref.gain_mask = MASK_MATURE;
        m->phase = FSM_MATURE_CTRL;
        m->time = 0.0f;
        return;
    }

    /* Ctrl: 参考层/控制层尚未接入, 这里只维护增益掩码 */
    if (detect != 0 && detect->fault == FAULT_WARN)
        ctx->ref.gain_mask = MASK_WARN;
    else
        ctx->ref.gain_mask = MASK_MATURE;
}
