/**
 * @file fsm_flight.c
 * @brief Flight 子状态机 (文档 13.9)
 */
#include "fsm_flight.h"
#include "model_generated.h"
#include "leg_kinematics.h"
#include <math.h>
#include <string.h>

void FsmFlight_Bind(FsmFlight_t *f, const FsmFlightIo *io)
{
    if (f == 0 || io == 0)
        return;
    f->io = *io;
}

void FsmFlight_Enter(FsmFlight_t *f, ChassisCtx_t *ctx)
{
    if (f == 0)
        return;
    f->phase = FSM_FLIGHT_INIT;
    f->time = 0.0f;
    f->output_valid = 0U;
    f->ds = 0.0f;
    f->speed_cmd = 0.0f;
    f->height_cmd = 0.0f;
    if (f->io.leg_ctrl)
        memset(f->io.leg_ctrl->support_trim, 0, sizeof(f->io.leg_ctrl->support_trim));
    if (ctx == 0)
        return;

    /* 位置偏差按速度方向单边限幅 (文档 13.9 Init) */
    f->ds = ctx->ref.position_ref - ctx->state.s;
    if (ctx->state.s_dot > 0.0f)
    {
        if (f->ds > 0.8f) f->ds = 0.8f;
        if (f->ds < 0.0f) f->ds = 0.0f;
    }
    else if (ctx->state.s_dot < 0.0f)
    {
        if (f->ds < -0.8f) f->ds = -0.8f;
        if (f->ds > 0.0f) f->ds = 0.0f;
    }
    else
    {
        f->ds = 0.0f;
    }
    f->speed_cmd = ctx->ref.speed_ref;
    f->height_cmd = ctx->ref.leg_len[0]; /* 高度指令用当前腿长近似 */
    /* 空中位置通道被掩码屏蔽, 参考同步到实测避免落地瞬间跳变 */
    ctx->ref.position_ref = ctx->state.s;
    ctx->ref.speed_ref = 0.0f;
    ctx->ref.yaw_rate_ref = 0.0f;
    ctx->ref.gain_mask = FSM_FLIGHT_MASK;
}

int FsmFlight_Step(FsmFlight_t *f, ChassisCtx_t *ctx,
                   const ChassisDetect_t *detect, float dt)
{
    int i;
    float leg_len[CHASSIS_LEG_NUM];

    if (f == 0 || ctx == 0)
        return 1;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    f->time += dt;
    f->output_valid = 0U;

    switch (f->phase)
    {
    case FSM_FLIGHT_INIT:
        f->phase = FSM_FLIGHT_AIR;
        f->time = 0.0f;
        break;

    case FSM_FLIGHT_AIR:
        if (!f->io.armed || f->io.estimator == 0 || f->io.leg_ctrl == 0 ||
            f->io.balance == 0 || f->io.virtual_input == 0)
            return 0;

        ctx->ref.gain_mask = FSM_FLIGHT_MASK;
        /* 空中只控腿摆角: 目标竖直, 俯仰参考取实测 (pitch 通道被掩码屏蔽) */
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            ctx->ref.leg_swing[i] = 0.0f;
            ctx->ref.leg_swing_dot[i] = 0.0f;
            leg_len[i] = f->io.estimator->joints.leg[i].length;
        }
        ctx->ref.pitch = ctx->state.theta_b;
        ctx->ref.pitch_dot = 0.0f;

        if (BalanceControl_Update(f->io.balance, &ctx->state, &ctx->ref,
                                  leg_len, f->io.virtual_input) != 0)
            return 0;

        /* 腿长: 触地腿沿用常规环, 悬空腿恒下推 80 N */
        f->io.leg_ctrl->gravity_scale = 1.0f;
        f->io.leg_ctrl->extend_assist = 0.0f;
        f->io.leg_ctrl->breakaway = 0.0f;
        f->io.leg_ctrl->vel_ref = 0.0f;
        f->io.leg_ctrl->damp = 120.0f;
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            uint8_t ground = (f->io.detect != 0) ? f->io.detect->on_ground[i] : 1U;
            if (!ground)
            {
                float l = f->io.estimator->joints.leg[i].length;
                f->io.leg_ctrl->force[i] =
                    (isfinite(l) && l < LEG_KIN_LEN_MAX - 0.02f) ? FSM_FLIGHT_PUSH_N : 0.0f;
                f->io.virtual_input->wheel_torque[i] = 0.0f; /* 悬空轮不出力 */
            }
            else if ((f->io.tick % 2U) == 0U)
            {
                LegLengthCtrl_Update(f->io.leg_ctrl, i,
                                     &f->io.estimator->joints.leg[i],
                                     ctx->ref.leg_len[i], 0.002f);
            }
        }
        f->output_valid = 1U;

        /* 双腿触地 -> Return (文档 13.9) */
        if (f->io.detect != 0 && f->io.detect->on_ground[0] &&
            f->io.detect->on_ground[1])
        {
            f->phase = FSM_FLIGHT_RETURN;
            f->time = 0.0f;
        }
        break;

    case FSM_FLIGHT_RETURN:
        /* 交接: 参考同步实测, 位置参考带 Δs 交回 Mature */
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            ctx->ref.leg_swing[i] = ctx->state.theta_l[i];
            ctx->ref.leg_swing_dot[i] = 0.0f;
        }
        ctx->ref.pitch = ctx->state.theta_b;
        ctx->ref.pitch_dot = ctx->state.theta_b_dot;
        ctx->ref.position_ref = ctx->state.s + f->ds;
        ctx->ref.speed_ref = f->speed_cmd;
        ctx->ref.gain_mask = 0x3FFU;
        return 1;

    default:
        break;
    }
    return 0;
}
