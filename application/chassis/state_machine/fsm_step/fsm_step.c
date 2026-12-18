/**
 * @file fsm_step.c
 * @brief 上台阶子状态机 (20 cm 台阶: 后退-抬升-前进-后摆-收腿-翻轮-落稳)
 */
#include "fsm_step.h"
#include "leg_kinematics.h"
#include <math.h>
#include <string.h>

void FsmStep_Bind(FsmStep_t *s, const FsmStepIo *io)
{
    if (s == 0 || io == 0)
        return;
    s->io = *io;
}

void FsmStep_Enter(FsmStep_t *s, ChassisCtx_t *ctx, ChassisStepType_e type)
{
    int i;
    if (s == 0)
        return;
    s->phase = FSM_STEP_INIT;
    s->type = type;
    s->time = 0.0f;
    s->output_valid = 0U;
    s->ds = 0.0f;
    s->speed_cmd = 0.0f;
    if (s->io.leg_ctrl)
    {
        memset(s->io.leg_ctrl->support_trim, 0,
               sizeof(s->io.leg_ctrl->support_trim));
        s->io.leg_ctrl->output_scale = 1.0f;
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            PIDReset(&s->io.leg_ctrl->pid[i]);
            s->io.leg_ctrl->vel_integ[i] = 0.0f;
            s->io.leg_ctrl->len_rate_f[i] = 0.0f;
        }
    }
    if (s->io.balance)
    {
        BalanceControl_SetIntegralEnabled(s->io.balance, 0U);
        BalanceControl_SetLesoEnabled(s->io.balance, 0U);
        s->io.balance->speed_err_limit = 1.0f;
    }
    if (ctx == 0)
        return;
    s->ds = ctx->ref.position_ref - ctx->state.s;
    if (s->ds > 0.5f) s->ds = 0.5f;
    if (s->ds < -0.5f) s->ds = -0.5f;
    s->speed_cmd = ctx->ref.speed_ref;
    s->start_s = ctx->state.s;
    s->hold_len = ctx->ref.leg_len[0];
    if (s->io.estimator != 0)
    {
        s->hold_len = 0.0f;
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            float l = s->io.estimator->joints.leg[i].length;
            float th = s->io.estimator->joints.leg[i].swing;
            if (isfinite(l))
            {
                ctx->ref.leg_len[i] = l;
                s->hold_len += 0.5f * l;
            }
            if (isfinite(th)) ctx->ref.leg_swing[i] = th;
            ctx->ref.leg_swing_dot[i] = 0.0f;
            ctx->ref.leg_len_dot[i] = 0.0f;
        }
    }
    if (!isfinite(s->hold_len) || s->hold_len <= 0.0f)
        s->hold_len = 0.115f;
}

/* 腿摆角 PD: 目标为世界系摆角 (扣除车体俯仰) */
static float step_swing_torque(float target, float th, float thd,
                               float theta_b, float thb_dot)
{
    float th_w = th - theta_b;
    float thd_w = thd - thb_dot;
    float err = target - th_w;
    float m = 120.0f * err - 6.0f * thd_w;
    if (err > 0.01f) m -= 2.5f;
    else if (err < -0.01f) m += 2.5f;
    if (m > 12.0f) m = 12.0f;
    if (m < -12.0f) m = -12.0f;
    return m;
}

static float clampf_step(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

typedef enum
{
    STEP_CTRL_LQR_WHEEL = 0, /* LQR 仅控轮矩 (速度+俯仰), 腿摆用 PD */
    STEP_CTRL_LQR_FULL = 1,  /* LQR 控轮矩+腿摆矩, 目标腿摆角写入 LQR */
    STEP_CTRL_WHEEL_TQ = 2   /* 固定轮矩, 腿摆用 PD */
} StepCtrlMode_e;

static uint8_t step_track(FsmStep_t *s, ChassisCtx_t *ctx,
                          float target_len, float target_swing,
                          StepCtrlMode_e mode, float speed_ref,
                          float pitch_ref, float const_wheel_torque,
                          float gravity_scale, float ff_scale, float dt)
{
    int i;
    float len_step = FSM_STEP_LEN_RATE * dt;
    float swing_step = FSM_STEP_SWING_RATE * dt;
    uint8_t len_ok = 1U, swing_ok = 1U;
    float l_now[CHASSIS_LEG_NUM];

    s->io.leg_ctrl->body_pitch = ctx->state.theta_b;
    s->io.leg_ctrl->gravity_scale = gravity_scale;
    s->io.leg_ctrl->gravity_ff_scale = ff_scale;
    s->io.leg_ctrl->extend_assist = 0.0f;
    s->io.leg_ctrl->breakaway = 0.0f;
    s->io.leg_ctrl->vel_ref = 0.0f;
    s->io.leg_ctrl->damp = 120.0f;

    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        const LegState_t *leg = &s->io.estimator->joints.leg[i];
        float l = isfinite(leg->length) ? leg->length : 0.2f;
        float th = isfinite(leg->swing) ? leg->swing : 0.0f;
        float ref = ctx->ref.leg_len[i];
        float rs = ctx->ref.leg_swing[i];

        if (target_len > ref + len_step) ref += len_step;
        else if (target_len < ref - len_step) ref -= len_step;
        else ref = target_len;
        ref = clampf_step(ref, LEG_KIN_LEN_MIN, LEG_KIN_LEN_MAX);
        ctx->ref.leg_len[i] = ref;

        if (target_swing > rs + swing_step) rs += swing_step;
        else if (target_swing < rs - swing_step) rs -= swing_step;
        else rs = target_swing;
        ctx->ref.leg_swing[i] = rs;
        ctx->ref.leg_swing_dot[i] = 0.0f;

        l_now[i] = l;
        if (fabsf(l - target_len) >= 0.025f) len_ok = 0U;
        if (fabsf(th - target_swing) >= 0.349f) swing_ok = 0U;
    }

    if (s->io.balance != 0 && mode != STEP_CTRL_WHEEL_TQ)
    {
        ChassisRef_t ref = ctx->ref;
        ref.position_ref = ctx->state.s;
        ref.speed_ref = speed_ref;
        ref.pitch = pitch_ref;
        ref.pitch_dot = 0.0f;
        ref.yaw_ref = ctx->state.phi;
        ref.yaw_rate_ref = 0.0f;
        ref.leg_swing[0] = ref.leg_swing[1] = target_swing;
        ref.leg_swing_dot[0] = ref.leg_swing_dot[1] = 0.0f;
        ref.gain_mask = (mode == STEP_CTRL_LQR_FULL) ? 0x3FFU : 0x302U;
        BalanceControl_SetIntegralEnabled(s->io.balance, 0U);
        BalanceControl_SetLesoEnabled(s->io.balance, 0U);
        s->io.balance->speed_err_limit = 1.0f;
        (void)BalanceControl_Update(s->io.balance, &ctx->state, &ref,
                                    l_now, s->io.virtual_input);
    }

    if (mode == STEP_CTRL_LQR_WHEEL || mode == STEP_CTRL_WHEEL_TQ)
    {
        if (mode == STEP_CTRL_WHEEL_TQ)
        {
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                s->io.virtual_input->wheel_torque[i] = const_wheel_torque;
        }
        /* 腿摆轨迹覆盖 LQR/占位腿摆矩 */
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            const LegState_t *leg = &s->io.estimator->joints.leg[i];
            float th = isfinite(leg->swing) ? leg->swing : 0.0f;
            float thd = isfinite(leg->swing_dot) ? leg->swing_dot : 0.0f;
            s->io.virtual_input->leg_torque[i] =
                step_swing_torque(ctx->ref.leg_swing[i], th, thd,
                                  ctx->state.theta_b, ctx->state.theta_b_dot);
        }
    }
    else if (s->io.balance == 0)
    {
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            s->io.virtual_input->wheel_torque[i] = 0.0f;
    }

    if ((s->io.tick % 2U) == 0U)
    {
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
            LegLengthCtrl_Update(s->io.leg_ctrl, i,
                                 &s->io.estimator->joints.leg[i],
                                 ctx->ref.leg_len[i], 0.002f);
    }
    s->output_valid = 1U;
    return (uint8_t)(len_ok && swing_ok);
}

int FsmStep_Step(FsmStep_t *s, ChassisCtx_t *ctx,
                 const ChassisDetect_t *detect, float dt)
{
    int i;
    (void)detect;

    if (s == 0 || ctx == 0)
        return 1;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    s->time += dt;
    s->output_valid = 0U;

    switch (s->phase)
    {
    case FSM_STEP_INIT:
        ctx->ref.gain_mask = 0x3FFU;
        s->phase = FSM_STEP_BACKOFF;
        s->time = 0.0f;
        break;

    case FSM_STEP_BACKOFF:
    case FSM_STEP_SETTLE_PRE:
    case FSM_STEP_LIFT:
    case FSM_STEP_ADVANCE:
    case FSM_STEP_MOTION1:
    case FSM_STEP_HOOK1:
    case FSM_STEP_HOOK2:
    case FSM_STEP_SETTLE:
        if (!s->io.armed || s->io.estimator == 0 || s->io.leg_ctrl == 0 ||
            s->io.virtual_input == 0)
            return 0;

        if (s->phase == FSM_STEP_BACKOFF)
        {
            (void)step_track(s, ctx, s->hold_len, 0.0f,
                             STEP_CTRL_LQR_WHEEL,
                             FSM_STEP_BACKOFF_V, FSM_STEP_BACKOFF_PITCH,
                             0.0f, 1.0f, 1.0f, dt);
            if (s->time >= FSM_STEP_BACKOFF_T)
            {
                s->phase = FSM_STEP_SETTLE_PRE;
                s->time = 0.0f;
            }
        }
        else if (s->phase == FSM_STEP_SETTLE_PRE)
        {
            (void)step_track(s, ctx, s->hold_len, 0.0f,
                             STEP_CTRL_LQR_WHEEL,
                             0.0f, 0.0f, 0.0f, 1.0f, 1.0f, dt);
            if (s->time >= FSM_STEP_SETTLEPRE_T)
            {
                s->phase = FSM_STEP_LIFT;
                s->time = 0.0f;
            }
        }
        else if (s->phase == FSM_STEP_LIFT)
        {
            (void)step_track(s, ctx, FSM_STEP_LIFT_LEN, 0.0f,
                             STEP_CTRL_LQR_FULL, 0.0f, 0.0f, 0.0f,
                             1.0f, 1.0f, dt);
            if (s->time >= FSM_STEP_LIFT_T)
            {
                s->phase = FSM_STEP_ADVANCE;
                s->time = 0.0f;
            }
        }
        else if (s->phase == FSM_STEP_ADVANCE)
        {
            (void)step_track(s, ctx, FSM_STEP_ADVANCE_LEN, 0.0f,
                             STEP_CTRL_LQR_FULL, FSM_STEP_ADVANCE_V,
                             0.0f, 0.0f, 1.0f, 1.0f, dt);
            if (s->time >= FSM_STEP_ADVANCE_T)
            {
                s->phase = FSM_STEP_MOTION1;
                s->time = 0.0f;
            }
        }
        else if (s->phase == FSM_STEP_MOTION1)
        {
            (void)step_track(s, ctx, FSM_STEP_ADVANCE_LEN,
                             FSM_STEP_MOTION1_SWING,
                             STEP_CTRL_LQR_WHEEL, 0.0f, 0.0f, 0.0f,
                             1.0f, 1.0f, dt);
            if (s->time >= FSM_STEP_MOTION1_T)
            {
                s->phase = FSM_STEP_HOOK1;
                s->time = 0.0f;
            }
        }
        else if (s->phase == FSM_STEP_HOOK1)
        {
            (void)step_track(s, ctx, FSM_STEP_HOOK1_LEN,
                             FSM_STEP_HOOK1_SWING,
                             STEP_CTRL_LQR_FULL, 0.0f, 0.0f, 0.0f,
                             1.0f, 0.0f, dt);
            if (s->time >= FSM_STEP_HOOK1_T)
            {
                s->phase = FSM_STEP_HOOK2;
                s->time = 0.0f;
            }
        }
        else if (s->phase == FSM_STEP_HOOK2)
        {
            (void)step_track(s, ctx, FSM_STEP_HOOK2_LEN,
                             FSM_STEP_HOOK2_SWING,
                             STEP_CTRL_WHEEL_TQ, 0.0f, 0.0f,
                             FSM_STEP_HOOK2_WHEEL, 1.0f, 0.0f, dt);
            if (s->time >= FSM_STEP_HOOK2_T)
            {
                s->phase = FSM_STEP_SETTLE;
                s->time = 0.0f;
            }
        }
        else /* SETTLE */
        {
            (void)step_track(s, ctx, FSM_STEP_SETTLE_LEN, 0.0f,
                             STEP_CTRL_LQR_FULL, 0.0f, 0.0f, 0.0f,
                             1.0f, 1.0f, dt);
            if (s->time >= FSM_STEP_SETTLE_T)
            {
                s->phase = FSM_STEP_RETURN;
                s->time = 0.0f;
            }
        }
        break;

    case FSM_STEP_RETURN:
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            ctx->ref.leg_swing[i] = ctx->state.theta_l[i];
            ctx->ref.leg_swing_dot[i] = 0.0f;
        }
        ctx->ref.pitch = ctx->state.theta_b;
        ctx->ref.pitch_dot = ctx->state.theta_b_dot;
        ctx->ref.position_ref = ctx->state.s + s->ds;
        ctx->ref.speed_ref = s->speed_cmd;
        ctx->ref.gain_mask = 0x3FFU;
        return 1;

    default:
        break;
    }
    return 0;
}
