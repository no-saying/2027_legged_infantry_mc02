/**
 * @file fsm_recovery.c
 * @brief Recovery 子状态机 (阶段/计时骨架)
 */
#include "fsm_recovery.h"

#define PHASE_TIMEOUT 2.0f

void FsmRecovery_Enter(FsmRecovery_t *r, ChassisCtx_t *ctx)
{
    (void)ctx;
    if (r == 0)
        return;
    r->phase = FSM_RECOVERY_INIT;
    r->time = 0.0f;
    r->total_time = 0.0f;
}

int FsmRecovery_Step(FsmRecovery_t *r, ChassisCtx_t *ctx,
                     const ChassisDetect_t *detect, float dt)
{
    (void)detect;
    if (r == 0 || ctx == 0)
        return 1;
    if (dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    r->time += dt;
    r->total_time += dt;

    if (r->total_time * 1000.0f >= (float)CFG_TIMEOUT_RECOVERY_MS)
    {
        r->phase = FSM_RECOVERY_RETURN;
    }

    switch (r->phase)
    {
    case FSM_RECOVERY_INIT:
        /* TODO: 复位 PID/参考/卡死标志, 腿长参考设为最长 */
        r->phase = FSM_RECOVERY_TURN_OVER;
        r->time = 0.0f;
        break;

    case FSM_RECOVERY_TURN_OVER:
        /* TODO: 双腿同向旋转, 卡死检测 */
        if (r->time >= PHASE_TIMEOUT)
        {
            r->phase = FSM_RECOVERY_YAW_FRONT;
            r->time = 0.0f;
        }
        break;

    case FSM_RECOVERY_YAW_FRONT:
        /* TODO: 云台转到朝前/朝后 */
        if (r->time >= PHASE_TIMEOUT)
        {
            r->phase = FSM_RECOVERY_SWING;
            r->time = 0.0f;
        }
        break;

    case FSM_RECOVERY_SWING:
        /* TODO: 摆腿到起立预备角 */
        if (r->time >= PHASE_TIMEOUT)
        {
            r->phase = FSM_RECOVERY_DRAW_BACK;
            r->time = 0.0f;
        }
        break;

    case FSM_RECOVERY_DRAW_BACK:
        /* TODO: 收腿站起 */
        if (r->time >= PHASE_TIMEOUT)
        {
            r->phase = FSM_RECOVERY_RETURN;
            r->time = 0.0f;
        }
        break;

    case FSM_RECOVERY_RETURN:
        /* 交接: 清零位置/速度参考, 切 Mature */
        ctx->ref.speed_ref = 0.0f;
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
