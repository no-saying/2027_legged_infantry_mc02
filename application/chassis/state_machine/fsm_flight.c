/**
 * @file fsm_flight.c
 * @brief Flight 子状态机
 */
#include "fsm_flight.h"

#define MASK_FLIGHT 0x0F0U

void FsmFlight_Enter(FsmFlight_t *f, ChassisCtx_t *ctx)
{
    if (f == 0)
        return;
    f->phase = FSM_FLIGHT_INIT;
    f->time = 0.0f;
    if (ctx != 0)
        ctx->ref.gain_mask = MASK_FLIGHT;
}

int FsmFlight_Step(FsmFlight_t *f, ChassisCtx_t *ctx,
                   const ChassisDetect_t *detect, float dt)
{
    if (f == 0 || ctx == 0)
        return 1;
    if (dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    f->time += dt;

    switch (f->phase)
    {
    case FSM_FLIGHT_INIT:
        ctx->ref.gain_mask = MASK_FLIGHT;
        f->phase = FSM_FLIGHT_AIR;
        f->time = 0.0f;
        break;

    case FSM_FLIGHT_AIR:
        /* 空中: 只保留摆腿通道; 触地或超时 -> Return */
        ctx->ref.gain_mask = MASK_FLIGHT;
        if ((detect != 0 && detect->on_ground[0] && detect->on_ground[1]) ||
            f->time * 1000.0f >= (float)CFG_TIMEOUT_FLIGHT_MS)
        {
            f->phase = FSM_FLIGHT_RETURN;
            f->time = 0.0f;
        }
        break;

    case FSM_FLIGHT_RETURN:
        /* 交接: 参考同步到当前实际值 */
        ctx->ref.leg_swing[0] = ctx->state.theta_l[0];
        ctx->ref.leg_swing[1] = ctx->state.theta_l[1];
        ctx->ref.pitch = ctx->state.theta_b;
        ctx->ref.gain_mask = 0x3FFU;
        return 1;

    default:
        break;
    }
    return 0;
}
