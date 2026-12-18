/**
 * @file fsm_jump.c
 * @brief Jump 子状态机 (压腿/开环起跳/空中收腿/落地调姿)
 */
#include "fsm_jump.h"
#include "model_generated.h"
#include <math.h>
#include <string.h>

#define MASK_JUMP   0x3FCU
#define MASK_MATURE 0x3FFU
#define MASK_SWING  0x0F0U

void FsmJump_Bind(FsmJump_t *j, const FsmJumpIo *io)
{
    if (j == 0 || io == 0)
        return;
    j->io = *io;
}

static float clampf_j(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void FsmJump_Enter(FsmJump_t *j, ChassisCtx_t *ctx)
{
    int i;
    if (j == 0)
        return;
    j->phase = FSM_JUMP_INIT;
    j->time = 0.0f;
    j->ds = 0.0f;
    j->speed_cmd = 0.0f;
    j->land_time = 0.0f;
    j->confirm_cnt = 0U;
    j->output_valid = 0U;
    j->joint_tau_valid = 0U;
    memset(j->joint_tau, 0, sizeof(j->joint_tau));
    if (j->io.leg_ctrl)
    {
        memset(j->io.leg_ctrl->support_trim, 0,
               sizeof(j->io.leg_ctrl->support_trim));
        j->io.leg_ctrl->output_scale = 1.0f;
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            PIDReset(&j->io.leg_ctrl->pid[i]);
            j->io.leg_ctrl->vel_integ[i] = 0.0f;
            j->io.leg_ctrl->len_rate_f[i] = 0.0f;
        }
    }
    if (j->io.balance)
    {
        BalanceControl_SetIntegralEnabled(j->io.balance, 0U);
        BalanceControl_SetLesoEnabled(j->io.balance, 0U);
        j->io.balance->speed_err_limit = 1.0f;
    }
    if (ctx)
    {
        float ds = ctx->ref.position_ref - ctx->state.s;
        j->ds = isfinite(ds) ? clampf_j(ds, -0.8f, 0.8f) : 0.0f;
        j->speed_cmd = ctx->ref.speed_ref;
        ctx->ref.gain_mask = MASK_JUMP;
        ctx->ref.speed_ref = 0.0f;
        ctx->ref.yaw_rate_ref = 0.0f;
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            ctx->ref.leg_len[i] = ctx->sensor.leg_len[i] > 0.0f
                ? ctx->sensor.leg_len[i] : LEG_NOMINAL;
    }
}

int FsmJump_Step(FsmJump_t *j, ChassisCtx_t *ctx,
                 const ChassisDetect_t *detect, float dt)
{
    int i;
    if (j == 0 || ctx == 0)
        return 1;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    j->time += dt;
    j->output_valid = 0U;
    j->joint_tau_valid = 0U;

    switch (j->phase)
    {
    case FSM_JUMP_INIT:
        j->phase = FSM_JUMP_PRECOMPRESS;
        j->time = 0.0f;
        break;

    case FSM_JUMP_PRECOMPRESS:
        if (!j->io.armed || j->io.estimator == 0 || j->io.leg_ctrl == 0 ||
            j->io.balance == 0 || j->io.virtual_input == 0)
            return 0;
        {
            ChassisRef_t ref = ctx->ref;
            float l_now[CHASSIS_LEG_NUM];
            uint8_t done = 1U;
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                const LegState_t *leg = &j->io.estimator->joints.leg[i];
                l_now[i] = leg->length;
                ctx->ref.leg_len[i] = FSM_JUMP_PRECOMPRESS_LEN;
                if (fabsf(leg->length - FSM_JUMP_PRECOMPRESS_LEN) > 0.01f ||
                    fabsf(leg->length_dot) > 0.20f)
                    done = 0U;
            }
            j->io.leg_ctrl->body_pitch = ctx->state.theta_b;
            j->io.leg_ctrl->gravity_scale = 1.0f;
            j->io.leg_ctrl->gravity_ff_scale = 1.0f;
            j->io.leg_ctrl->extend_assist = 0.0f;
            j->io.leg_ctrl->breakaway = 0.0f;
            j->io.leg_ctrl->vel_ref = 0.0f;
            j->io.leg_ctrl->damp = 120.0f;
            ref.position_ref = ctx->state.s;
            ref.speed_ref = 0.0f;
            ref.pitch = 0.0f;
            ref.pitch_dot = 0.0f;
            ref.yaw_ref = ctx->state.phi;
            ref.yaw_rate_ref = 0.0f;
            ref.gain_mask = MASK_MATURE;
            BalanceControl_Update(j->io.balance, &ctx->state, &ref,
                                  l_now, j->io.virtual_input);
            if ((j->io.tick % 2U) == 0U)
                for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                    LegLengthCtrl_Update(j->io.leg_ctrl, i,
                                         &j->io.estimator->joints.leg[i],
                                         ctx->ref.leg_len[i], 0.002f);
            j->output_valid = 1U;
            if ((done && j->time >= 0.08f) || j->time >= 0.20f)
            {
                j->phase = FSM_JUMP_JUMP;
                j->time = 0.0f;
            }
        }
        break;

    case FSM_JUMP_JUMP:
        if (!j->io.armed || j->io.estimator == 0 || j->io.balance == 0 ||
            j->io.virtual_input == 0 || j->io.leg_ctrl == 0)
            return 0;
        {
            ChassisRef_t ref = ctx->ref;
            float l_now[CHASSIS_LEG_NUM];
            float push[CHASSIS_LEG_NUM];
            uint8_t done = 1U;
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                l_now[i] = j->io.estimator->joints.leg[i].length;
                if (l_now[i] < FSM_JUMP_LEN_DONE)
                    done = 0U;
            }
            ref.position_ref = ctx->state.s;
            ref.speed_ref = 0.0f;
            ref.pitch = 0.0f;
            ref.pitch_dot = 0.0f;
            ref.yaw_ref = ctx->state.phi;
            ref.yaw_rate_ref = 0.0f;
            ref.leg_swing[0] = ref.leg_swing[1] = 0.0f;
            ref.leg_swing_dot[0] = ref.leg_swing_dot[1] = 0.0f;
            ref.gain_mask = MASK_JUMP;
            BalanceControl_SetIntegralEnabled(j->io.balance, 0U);
            BalanceControl_SetLesoEnabled(j->io.balance, 0U);
            j->io.balance->speed_err_limit = 1.0f;
            (void)BalanceControl_Update(j->io.balance, &ctx->state, &ref,
                                        l_now, j->io.virtual_input);

            /* 开环起跳推力: 左右同等推力, 按腿长差做同步修正,
             * 任一侧达到目标长度后单独撤力, 避免 CAD 左右机构差异导致
             * 单侧过冲。腿摆/轮矩仍由 m_jump LQR 保持姿态。 */
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                float other = l_now[i ^ 1];
                if (l_now[i] >= FSM_JUMP_LEN_DONE)
                    push[i] = 0.0f;
                else
                    push[i] = clampf_j(FSM_JUMP_FORCE_N +
                                       FSM_JUMP_SYNC_GAIN * (other - l_now[i]),
                                       0.0f, FSM_JUMP_FORCE_MAX_N);
                LegLengthCtrl_UpdateGas(j->io.leg_ctrl, i,
                                        &j->io.estimator->joints.leg[i],
                                        ctx->state.theta_b);
                j->io.leg_ctrl->force[i] =
                    push[i] - j->io.leg_ctrl->gas_force[i];
            }
            j->io.leg_ctrl->gravity_scale = 1.0f;
            j->io.leg_ctrl->gravity_ff_scale = 1.0f;
            j->output_valid = 1U;
            j->joint_tau_valid = 0U;
            if (done || j->time >= FSM_JUMP_MAX_TIME)
            {
                for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                    ctx->ref.leg_len[i] = l_now[i];
                j->phase = FSM_JUMP_RECOVERY;
                j->time = 0.0f;
            }
        }
        break;

    case FSM_JUMP_RECOVERY:
        if (!j->io.armed || j->io.estimator == 0 || j->io.leg_ctrl == 0 ||
            j->io.virtual_input == 0)
            return 0;
        {
            uint8_t near = 1U;
            j->io.leg_ctrl->body_pitch = ctx->state.theta_b;
            j->io.leg_ctrl->gravity_scale = 1.0f;
            j->io.leg_ctrl->gravity_ff_scale = 0.0f;
            j->io.leg_ctrl->extend_assist = 0.0f;
            j->io.leg_ctrl->breakaway = 0.0f;
            j->io.leg_ctrl->vel_ref = 0.0f;
            j->io.leg_ctrl->damp = 30.0f;
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                const LegState_t *leg = &j->io.estimator->joints.leg[i];
                float ref = ctx->ref.leg_len[i];
                float step = FSM_JUMP_RECOVERY_RATE * dt;
                if (FSM_JUMP_RECOVERY_LEN < ref - step) ref -= step;
                else if (FSM_JUMP_RECOVERY_LEN > ref + step) ref += step;
                else ref = FSM_JUMP_RECOVERY_LEN;
                ctx->ref.leg_len[i] = clampf_j(ref, LEG_KIN_LEN_MIN,
                                               LEG_KIN_LEN_MAX);
                j->io.virtual_input->wheel_torque[i] = 0.0f;
                /* 空中收腿不再强扭摆角: 只做相对角速度阻尼, 避免
                 * 腿摆 PD 把机体反作用俯仰推到几十度。 */
                j->io.virtual_input->leg_torque[i] =
                    clampf_j(-2.0f * leg->swing_dot, -4.0f, 4.0f);
                if (fabsf(leg->length - FSM_JUMP_RECOVERY_LEN) > 0.02f)
                    near = 0U;
            }
            if ((j->io.tick % 2U) == 0U)
                for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                    LegLengthCtrl_Update(j->io.leg_ctrl, i,
                                         &j->io.estimator->joints.leg[i],
                                         ctx->ref.leg_len[i], 0.002f);
            j->output_valid = 1U;
            if (near) j->confirm_cnt++;
            else j->confirm_cnt = 0U;
            if ((j->confirm_cnt >= 20U) || j->time >= FSM_JUMP_RECOVERY_T)
            {
                j->phase = FSM_JUMP_AIR;
                j->time = 0.0f;
                j->land_time = 0.0f;
                j->confirm_cnt = 0U;
            }
        }
        break;

    case FSM_JUMP_AIR:
        if (!j->io.armed || j->io.estimator == 0 || j->io.leg_ctrl == 0 ||
            j->io.balance == 0 || j->io.virtual_input == 0)
            return 0;
        {
            ChassisRef_t ref;
            float leg_len[CHASSIS_LEG_NUM];
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                leg_len[i] = j->io.estimator->joints.leg[i].length;
                ctx->ref.leg_swing[i] = 0.0f;
                ctx->ref.leg_swing_dot[i] = 0.0f;
            }
            ctx->ref.pitch = ctx->state.theta_b;
            ctx->ref.pitch_dot = 0.0f;
            ctx->ref.gain_mask = MASK_SWING;
            ref = ctx->ref;
            BalanceControl_SetIntegralEnabled(j->io.balance, 0U);
            BalanceControl_SetLesoEnabled(j->io.balance, 0U);
            (void)BalanceControl_Update(j->io.balance, &ctx->state, &ref,
                                        leg_len, j->io.virtual_input);

            j->io.leg_ctrl->body_pitch = ctx->state.theta_b;
            j->io.leg_ctrl->gravity_scale = 1.0f;
            j->io.leg_ctrl->gravity_ff_scale = 0.0f;
            j->io.leg_ctrl->extend_assist = 0.0f;
            j->io.leg_ctrl->breakaway = 0.0f;
            j->io.leg_ctrl->vel_ref = 0.0f;
            j->io.leg_ctrl->damp = 60.0f;
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                /* 落地准备: 两腿同步收到固定腿长, 轮矩为零; 摆角由 m_air LQR 控 */
                ctx->ref.leg_len[i] = FSM_JUMP_AIR_LEN;
                j->io.virtual_input->wheel_torque[i] = 0.0f;
            }
            if ((j->io.tick % 2U) == 0U)
                for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                    LegLengthCtrl_Update(j->io.leg_ctrl, i,
                                         &j->io.estimator->joints.leg[i],
                                         ctx->ref.leg_len[i], 0.002f);
            j->output_valid = 1U;
            if (detect != 0 && detect->on_ground[0] && detect->on_ground[1])
            {
                j->land_time += dt;
                if (j->land_time >= FSM_JUMP_LAND_CONFIRM_S)
                {
                    j->phase = FSM_JUMP_RETURN;
                    j->time = 0.0f;
                }
            }
            else
            {
                j->land_time = 0.0f;
            }
        }
        break;

    case FSM_JUMP_RETURN:
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            ctx->ref.leg_swing[i] = ctx->state.theta_l[i];
            ctx->ref.leg_swing_dot[i] = 0.0f;
        }
        ctx->ref.pitch = ctx->state.theta_b;
        ctx->ref.pitch_dot = ctx->state.theta_b_dot;
        ctx->ref.position_ref = ctx->state.s + j->ds;
        ctx->ref.speed_ref = j->speed_cmd;
        ctx->ref.gain_mask = MASK_MATURE;
        j->output_valid = 0U;
        j->joint_tau_valid = 0U;
        return 1;

    default:
        break;
    }
    return 0;
}
