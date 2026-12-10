/**
 * @file fsm_step.c
 * @brief 上台阶子状态机 (文档 13.10)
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
    if (s == 0)
        return;
    s->phase = FSM_STEP_INIT;
    s->type = type;
    s->time = 0.0f;
    s->output_valid = 0U;
    s->ds = 0.0f;
    s->speed_cmd = 0.0f;
    if (s->io.leg_ctrl)
        memset(s->io.leg_ctrl->support_trim, 0, sizeof(s->io.leg_ctrl->support_trim));
    if (ctx == 0)
        return;
    /* 锁存动作起点与位置偏差 (文档 13.10 Init, 限幅 ±0.5 m) */
    s->ds = ctx->ref.position_ref - ctx->state.s;
    if (s->ds > 0.5f) s->ds = 0.5f;
    if (s->ds < -0.5f) s->ds = -0.5f;
    s->speed_cmd = ctx->ref.speed_ref;
}

/* 腿摆角 PD: 目标为世界系摆角 (扣除车体俯仰) */
static float step_swing_torque(float target, float th, float thd,
                               float theta_b, float thb_dot)
{
    float th_w = th - theta_b;
    float thd_w = thd - thb_dot;
    float err = target - th_w;
    float m = 120.0f * err - 6.0f * thd_w;
    if (err > 0.01f) m -= 2.5f; /* 静摩擦前馈 */
    else if (err < -0.01f) m += 2.5f;
    if (m > 12.0f) m = 12.0f;
    if (m < -12.0f) m = -12.0f;
    return m;
}

int FsmStep_Step(FsmStep_t *s, ChassisCtx_t *ctx,
                 const ChassisDetect_t *detect, float dt)
{
    int i;
    uint8_t all_len, all_swing;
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
        if (s->io.ctx != 0)
            s->io.ctx->ref.gain_mask = 0x3FFU;
        s->phase = FSM_STEP_MOTION1;
        s->time = 0.0f;
        break;

    case FSM_STEP_MOTION1:
    case FSM_STEP_MOTION2:
        if (!s->io.armed || s->io.estimator == 0 || s->io.leg_ctrl == 0 ||
            s->io.virtual_input == 0)
            return 0;

        {
            float target_swing = (s->phase == FSM_STEP_MOTION1) ?
                                 FSM_STEP_SWING_RAD : 0.0f;
            float target_len = (s->phase == FSM_STEP_MOTION1) ?
                               FSM_STEP_LEN_MID : LEG_DRAW_MIN;
            float swing_step = FSM_STEP_SWING_RATE * dt;
            float len_step = FSM_STEP_LEN_RATE * dt;

            all_len = 1U;
            all_swing = 1U;
            s->io.leg_ctrl->gravity_scale = 1.0f;
            s->io.leg_ctrl->extend_assist = 0.0f;
            s->io.leg_ctrl->breakaway = 0.0f;
            s->io.leg_ctrl->vel_ref = 0.0f;
            s->io.leg_ctrl->damp = 120.0f;

            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                const LegState_t *leg = &s->io.estimator->joints.leg[i];
                float th = isfinite(leg->swing) ? leg->swing : 0.0f;
                float thd = isfinite(leg->swing_dot) ? leg->swing_dot : 0.0f;
                float l = isfinite(leg->length) ? leg->length : 0.2f;
                float ref = ctx->ref.leg_len[i];

                /* 腿长参考按 1.8 m/s 限速 */
                if (target_len > ref + len_step) ref += len_step;
                else if (target_len < ref - len_step) ref -= len_step;
                else ref = target_len;
                if (ref < LEG_KIN_LEN_MIN) ref = LEG_KIN_LEN_MIN;
                if (ref > LEG_KIN_LEN_MAX) ref = LEG_KIN_LEN_MAX;
                ctx->ref.leg_len[i] = ref;

                /* 摆角参考限速, 轮矩全程为零 */
                {
                    float rs = ctx->ref.leg_swing[i];
                    if (target_swing > rs + swing_step) rs += swing_step;
                    else if (target_swing < rs - swing_step) rs -= swing_step;
                    else rs = target_swing;
                    ctx->ref.leg_swing[i] = rs;
                    ctx->ref.leg_swing_dot[i] = 0.0f;
                    s->io.virtual_input->leg_torque[i] =
                        step_swing_torque(rs, th, thd,
                                          ctx->state.theta_b,
                                          ctx->state.theta_b_dot);
                }
                s->io.virtual_input->wheel_torque[i] = 0.0f;

                if (fabsf(l - target_len) >= 0.05f)
                    all_len = 0U;
                if (s->phase == FSM_STEP_MOTION1)
                {
                    if (fabsf(th - target_swing) >= FSM_STEP_SWING_TOL)
                        all_swing = 0U;
                }
                else if (fabsf(th) >= FSM_STEP_VERTICAL_TOL)
                {
                    all_swing = 0U;
                }
            }

            if ((s->io.tick % 2U) == 0U)
            {
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    LegLengthCtrl_Update(s->io.leg_ctrl, i,
                                         &s->io.estimator->joints.leg[i],
                                         ctx->ref.leg_len[i], 0.002f);
            }
            s->output_valid = 1U;

            if (all_len && all_swing)
            {
                if (s->phase == FSM_STEP_MOTION1)
                {
                    s->phase = FSM_STEP_MOTION2;
                    s->time = 0.0f;
                }
                else
                {
                    s->phase = FSM_STEP_RETURN;
                    s->time = 0.0f;
                }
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
