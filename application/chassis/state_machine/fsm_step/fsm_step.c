/**
 * @file fsm_step.c
 * @brief 上台阶子状态机 (20 cm 台阶: 后退-抬升-前进-后摆-收腿-翻轮-落稳)
 */
#include "fsm_step.h"
#include "leg_kinematics.h"
#include <math.h>
#include <string.h>

/* 上台阶收腿左右同步差模力: 参考 Mature 同步环, 上台阶承重/单侧卡住时
 * 需要更大的差模权限, 防止一条腿已经收回而另一条仍伸长. */
#define STEP_LEG_SYNC_KP          500.0f
#define STEP_LEG_SYNC_KD          40.0f
#define STEP_LEG_SYNC_DEADBAND_M  0.0010f
#define STEP_LEG_SYNC_MAX_N       80.0f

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
    s->stall_t = 0.0f;
    s->hook_s = 0.0f;
    s->climb_t = 0.0f;
    s->ready_t = 0.0f;
    s->climbed = 0U;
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
                          float gravity_scale, float ff_scale,
                          uint8_t retract_extra, float dt)
{
    int i;
    float len_step = FSM_STEP_LEN_RATE * dt;
    float swing_step = FSM_STEP_SWING_RATE * dt;
    uint8_t len_ok = 1U, swing_ok = 1U;
    float l_now[CHASSIS_LEG_NUM];
    float roll_off = 0.0f;

    s->io.leg_ctrl->body_pitch = ctx->state.theta_b;
    s->io.leg_ctrl->gravity_scale = gravity_scale;
    s->io.leg_ctrl->gravity_ff_scale = ff_scale;
    s->io.leg_ctrl->extend_assist = 0.0f;
    s->io.leg_ctrl->breakaway = 0.0f;
    s->io.leg_ctrl->vel_ref = 0.0f;
    s->io.leg_ctrl->damp = 120.0f;

    /* 上台阶时没有 Mature 的横滚环; 一侧轮先碰到台阶立面时车体会滚转,
     * 导致左右腿动作严重不对称并翻倒。这里沿用 Mature 的 tan(roll)+
     * roll_rate 差动腿长做土法找平, 限幅 20mm。 */
    if (s->io.raw != 0)
    {
        float g = s->io.raw->imu.roll;
        float gd = s->io.raw->imu.gyro[0];
        float tg = tanf(g);
        if (isfinite(tg) && isfinite(gd))
            roll_off = clampf_step(-MATURE_ROLL_KP * tg -
                                   MATURE_ROLL_KD * gd, -0.020f, 0.020f);
    }
    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        const LegState_t *leg = &s->io.estimator->joints.leg[i];
        float l = isfinite(leg->length) ? leg->length : 0.2f;
        float th = isfinite(leg->swing) ? leg->swing : 0.0f;
        float tl = target_len +
            ((i == LEG_SIDE_LEFT) ? roll_off : -roll_off);
        float ref = ctx->ref.leg_len[i];
        float rs = ctx->ref.leg_swing[i];

        if (tl > ref + len_step) ref += len_step;
        else if (tl < ref - len_step) ref -= len_step;
        else ref = tl;
        ref = clampf_step(ref, LEG_KIN_LEN_MIN, LEG_KIN_LEN_MAX);
        ctx->ref.leg_len[i] = ref;

        if (target_swing > rs + swing_step) rs += swing_step;
        else if (target_swing < rs - swing_step) rs -= swing_step;
        else rs = target_swing;
        ctx->ref.leg_swing[i] = rs;
        ctx->ref.leg_swing_dot[i] = 0.0f;

        l_now[i] = l;
        if (fabsf(l - tl) >= 0.025f) len_ok = 0U;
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
        /* WHEEL 模式: 速度 + 俯仰 + 偏航 (0x30E)。以前 0x302 关掉偏航,
         * 上台阶时一侧轮先碰到/翻上台阶顶, 等轮矩把车体越带越歪;
         * 带偏载(随机载重)时几十度偏航甚至把另一侧轮带下台阶.
         * 保留腿摆位由 PD 轨迹接管, 但轮差动仍须闭环纠偏航. */
        ref.gain_mask = (mode == STEP_CTRL_LQR_FULL) ? 0x3FFU : 0x30EU;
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
    if (mode != STEP_CTRL_WHEEL_TQ && const_wheel_torque != 0.0f)
    {
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            float t = s->io.virtual_input->wheel_torque[i] + const_wheel_torque;
            if (t > 3.0f) t = 3.0f;
            if (t < -3.0f) t = -3.0f;
            s->io.virtual_input->wheel_torque[i] = t;
        }
    }

    if ((s->io.tick % 2U) == 0U)
    {
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            LegLengthCtrl_Update(s->io.leg_ctrl, i,
                                 &s->io.estimator->joints.leg[i],
                                 ctx->ref.leg_len[i], 0.002f);
            if (retract_extra && ctx->ref.leg_len[i] < l_now[i] - 0.005f)
            {
                float extra = (l_now[i] - ctx->ref.leg_len[i]) * 2500.0f;
                if (extra > 160.0f) extra = 160.0f;
                s->io.leg_ctrl->force[i] -= extra;
            }
        }
        /* 左右腿实际腿长同步: 一侧收得快/另一侧被卡住时施加差模力. */
        {
            const LegState_t *lg0 = &s->io.estimator->joints.leg[0];
            const LegState_t *lg1 = &s->io.estimator->joints.leg[1];
            float e0 = ctx->ref.leg_len[0] - lg0->length;
            float e1 = ctx->ref.leg_len[1] - lg1->length;
            float b0 = ctx->ref.leg_len[0] - l_now[0];
            float b1 = ctx->ref.leg_len[1] - l_now[1];
            float ediff = (isfinite(b1) && isfinite(b0)) ? (b1 - b0) : (e1 - e0);
            float vdiff = lg1->length_dot - lg0->length_dot;
            if (isfinite(ediff) && isfinite(vdiff) &&
                fabsf(ediff) > STEP_LEG_SYNC_DEADBAND_M)
            {
                float ex = ediff - copysignf(STEP_LEG_SYNC_DEADBAND_M, ediff);
                float sync = STEP_LEG_SYNC_KP * ex - STEP_LEG_SYNC_KD * vdiff;
                if (sync > STEP_LEG_SYNC_MAX_N) sync = STEP_LEG_SYNC_MAX_N;
                if (sync < -STEP_LEG_SYNC_MAX_N) sync = -STEP_LEG_SYNC_MAX_N;
                s->io.leg_ctrl->force[LEG_SIDE_LEFT] -= sync;
                s->io.leg_ctrl->force[LEG_SIDE_RIGHT] += sync;
            }
        }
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
                             0.0f, 1.0f, 1.0f, 1U, dt);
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
                             0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1U, dt);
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
                             1.0f, 1.0f, 1U, dt);
            if (s->time >= FSM_STEP_LIFT_T)
            {
                s->phase = FSM_STEP_ADVANCE;
                s->time = 0.0f;
            }
        }
        else if (s->phase == FSM_STEP_ADVANCE)
        {
            float v = ctx->state.s_dot;
            float th_abs = fmaxf(fabsf(ctx->state.theta_l[0]),
                                 fabsf(ctx->state.theta_l[1]));
            uint8_t hit = 0U;
            (void)step_track(s, ctx, FSM_STEP_ADVANCE_LEN, 0.0f,
                             STEP_CTRL_LQR_FULL, FSM_STEP_ADVANCE_V,
                             0.0f, 0.0f, 1.0f, 1.0f, 1U, dt);
            if (isfinite(v) &&
                ((v < FSM_STEP_ADVANCE_V - 0.15f) ||
                 (fabsf(v) < 0.06f) ||
                 fabsf(ctx->state.theta_b) > 0.12f || th_abs > 0.25f))
                hit = 1U;
            if (s->time >= 0.25f && hit)
                s->stall_t += dt;
            else
                s->stall_t = 0.0f;
            if (s->stall_t >= 0.10f || s->time >= FSM_STEP_ADVANCE_T)
            {
                s->phase = FSM_STEP_MOTION1;
                s->time = 0.0f;
                s->stall_t = 0.0f;
            }
        }
        else if (s->phase == FSM_STEP_MOTION1)
        {
            (void)step_track(s, ctx, FSM_STEP_ADVANCE_LEN,
                             FSM_STEP_MOTION1_SWING,
                             STEP_CTRL_LQR_WHEEL, 0.0f, 0.200f, 0.0f,
                             1.0f, 1.0f, 1U, dt);
            if (s->time >= FSM_STEP_MOTION1_T)
            {
                s->phase = FSM_STEP_HOOK1;
                s->time = 0.0f;
            }
        }
        else if (s->phase == FSM_STEP_HOOK1)
        {
            uint8_t len_ok = 1U, sw_ok = 1U;
            (void)step_track(s, ctx, FSM_STEP_HOOK1_LEN,
                             FSM_STEP_HOOK1_SWING,
                             STEP_CTRL_LQR_WHEEL, 0.0f, 0.0f, 0.0f,
                             1.0f, 0.0f, 1U, dt);
            if (s->io.estimator != 0)
            {
                int j;
                for (j = 0; j < CHASSIS_LEG_NUM; ++j)
                {
                    float l = s->io.estimator->joints.leg[j].length;
                    float th = s->io.estimator->joints.leg[j].swing;
                    if (!isfinite(l) || fabsf(l - FSM_STEP_HOOK1_LEN) >= 0.05f)
                        len_ok = 0U;
                    if (!isfinite(th) ||
                        fabsf(fabsf(th) - fabsf(FSM_STEP_HOOK1_SWING)) >= 0.349f)
                        sw_ok = 0U;
                }
            }
            if ((len_ok && sw_ok && s->time >= 0.25f) || s->time >= 1.5f)
            {
                s->phase = FSM_STEP_HOOK2;
                s->time = 0.0f;
                s->hook_s = ctx->state.s;
                s->climb_t = 0.0f;
                s->climbed = 0U;
            }
        }
        else if (s->phase == FSM_STEP_HOOK2)
        {
            (void)step_track(s, ctx, FSM_STEP_HOOK2_LEN,
                             FSM_STEP_HOOK2_SWING,
                             STEP_CTRL_LQR_WHEEL, -0.080f, 0.0f,
                             FSM_STEP_HOOK2_WHEEL, 1.0f, 0.0f, 0U, dt);
            /* 判定有没有真正蹭上台阶顶: 轮子必须确实在转, 同时车体
             * 相对 Hook2 起点向前移动(若轮子只是在立面打转, 车体位移
             * 和速度接近 0, 不会置 climbed)。 */
            {
                float ds = ctx->state.s - s->hook_s;
                uint8_t wheel_moving = 0U;
                if (s->io.raw != 0)
                {
                    float wl = fabsf(s->io.raw->wheel_omega[0]);
                    float wr = fabsf(s->io.raw->wheel_omega[1]);
                    if ((isfinite(wl) && wl > 0.5f) ||
                        (isfinite(wr) && wr > 0.5f))
                        wheel_moving = 1U;
                }
                if (isfinite(ds) && ds > 0.035f &&
                    isfinite(ctx->state.s_dot) && ctx->state.s_dot > 0.05f &&
                    wheel_moving)
                    s->climb_t += dt;
                else
                    s->climb_t = 0.0f;
                if (s->climb_t >= 0.050f)
                    s->climbed = 1U;
            }
            if (s->climbed || s->time >= FSM_STEP_HOOK2_T)
            {
                s->phase = FSM_STEP_SETTLE;
                s->time = 0.0f;
                s->ready_t = 0.0f;
            }
        }
        else /* SETTLE */
        {
            (void)step_track(s, ctx, FSM_STEP_SETTLE_LEN, 0.0f,
                             STEP_CTRL_LQR_FULL, 0.0f, 0.0f, 0.0f,
                             1.0f, 1.0f, 1U, dt);
            /* 已确认蹭上顶后, 等车体减速/姿态收稳再 Return; 未确认时
             * 由超时兜底, 交给 Recovery 处理。 */
            {
                uint8_t ok = s->climbed ? 1U : 0U;
                if (!isfinite(ctx->state.s_dot) ||
                    fabsf(ctx->state.s_dot) >= 0.25f)
                    ok = 0U;
                if (!isfinite(ctx->state.theta_b) ||
                    fabsf(ctx->state.theta_b) >= 0.30f)
                    ok = 0U;
                if (!isfinite(ctx->state.theta_b_dot) ||
                    fabsf(ctx->state.theta_b_dot) >= 0.50f)
                    ok = 0U;
                if (s->io.raw != 0 &&
                    (!isfinite(s->io.raw->imu.roll) ||
                     fabsf(s->io.raw->imu.roll) >= 0.25f ||
                     !isfinite(s->io.raw->imu.gyro[0]) ||
                     fabsf(s->io.raw->imu.gyro[0]) >= 0.60f))
                    ok = 0U;
                if (ctx->detect.liftoff ||
                    !ctx->detect.on_ground[0] || !ctx->detect.on_ground[1])
                    ok = 0U;
                if (ok)
                    s->ready_t += dt;
                else
                    s->ready_t = 0.0f;
            }
            if ((s->ready_t >= 0.150f) || s->time >= FSM_STEP_SETTLE_T)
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
