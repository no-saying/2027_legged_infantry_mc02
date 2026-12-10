/**
 * @file fsm_recovery.c
 * @brief Recovery 子状态机 = 起身序列 (摆正 -> 抬升 -> 交接)
 *
 * 台架起身与实验性地面恢复分别由 CHASSIS_RECOVERY_FALL_SEQ 选择。
 * 地面恢复尚未通过侧倒和翻覆验证，仅用于仿真。
 *
 * 硬件访问全部通过 FsmRecoveryIo (chassis.c 在 ChassisInit 绑定), 本模块
 * 不直接接触电机/输出映射; 虚拟输入写到 ctx->input, 由 chassis.c 下发。
 * 恢复期间 FaultDetect 关闭 (PDF 11.2), 因此这里保留原起身分支的安全
 * 判据: 45° 摆角/非有限状态/超时/水平速度 -> hard_stop。
 */
#include "fsm_recovery.h"
#include "model_generated.h"
#include "leg_kinematics.h"
#include <math.h>
#include <string.h>

#define RECOVERY_DEG2RAD 0.017453292519943295f

static int FsmRecovery_FallStep(FsmRecovery_t *r, ChassisCtx_t *ctx,
                                const ChassisDetect_t *detect, float dt);

void FsmRecovery_Bind(FsmRecovery_t *r, const FsmRecoveryIo *io)
{
    if (r == 0 || io == 0)
        return;
    r->io = *io;
}

void FsmRecovery_Enter(FsmRecovery_t *r, ChassisCtx_t *ctx)
{
    int k;

    (void)ctx;
    if (r == 0)
        return;

    r->phase = FSM_RECOVERY_IDLE;
    r->time = 0.0f;
    r->total_time = 0.0f;
    r->active = 0U;
    r->completed = 0U;
    r->output_valid = 0U;
    r->armed_prev = 0U;
    r->run_started = 0U;
    r->stable_cnt = 0U;
    r->swing_ok = 1U;
    r->ff_scale = 0.0f;
    r->break_scale = 0.0f;
    r->break_moving = 0U;
    r->v_ground = 0.0f;
    r->v_body = 0.0f;
    r->w_l = 0.0f;
    r->w_r = 0.0f;
    r->len_max = 0.0f;
    r->seq_fall = 0U;
    r->sweep_dir = 1;
    r->over_cnt = 0U;
    r->phase_timer = 0.0f;
    for (k = 0; k < CHASSIS_LEG_NUM; ++k)
    {
        r->fall_swing[k] = 0.0f;
        r->stuck_timer[k] = 0.0f;
        r->stuck[k] = 0U;
        r->swing_escape[k] = 0U;
        r->start_len[k] = 0.0f;
        r->h0[k] = 0.0f;
        r->h_ref[k] = 0.0f;
        r->len_ref[k] = 0.0f;
        r->len_rate_f[k] = 0.0f;
        r->m_theta[k] = 0.0f;
    }

    if (r->io.handover)
        StandupHandover_Reset(r->io.handover);

    r->t0 = r->io.now_ms;

    /* 待命不锁存过期位姿、不消耗起身超时；首次 arm 在 Step 重入。 */
    if (!r->io.armed || r->io.estimator == 0 ||
        r->io.leg_ctrl == 0 || r->io.ctx == 0)
        return;
    r->run_started = 1U;

    for (k = 0; k < CHASSIS_LEG_NUM; ++k)
    {
        float l = r->io.estimator->joints.leg[k].length;
        float sw = r->io.estimator->joints.leg[k].swing;
        if (!isfinite(l) || l < LEG_KIN_LEN_MIN - 0.015f || l > LEG_KIN_LEN_MAX + 0.015f)
            l = 0.25f;
        if (!isfinite(sw))
            sw = 0.0f;
        r->start_len[k] = l;
        /* 竖直投影高度 h = l*cosθ, 摆正过程中保持不变 */
        r->h0[k] = l * cosf(sw);
        r->h_ref[k] = r->h0[k];
        r->len_ref[k] = l;
        PIDReset(&r->io.leg_ctrl->pid[k]);
        r->io.leg_ctrl->support_trim[k] = 0.0f;
    }
    /* 摆正阶段两腿朝同一个竖直高度收 (入口高度平均), 主动拉平腿长差,
     * 否则入口差 >10mm 时摆正退出条件永不满足。 */
    r->h0_sym = 0.5f * (r->h0[0] + r->h0[1]);
    r->h_ref[0] = r->h0_sym;
    r->h_ref[1] = r->h0_sym;
    r->io.leg_ctrl->len_rate_f[0] = 0.0f; /* 清掉上一轮的速率, 避免误判"已动" */
    r->io.leg_ctrl->len_rate_f[1] = 0.0f;
    r->io.leg_ctrl->breakaway = 0.0f;

#if CHASSIS_RECOVERY_FALL_SEQ
    /* 实验性地面恢复；只在显式启用时使用。 */
    r->seq_fall = 1U;
    r->active = 1U;
    r->phase = FSM_RECOVERY_FALL_INIT;
    r->sweep_dir = 1;
    r->over_cnt = 0U;
    r->phase_timer = 0.0f;
    for (k = 0; k < CHASSIS_LEG_NUM; ++k)
    {
        float sw = r->io.estimator->joints.leg[k].swing;
        r->fall_swing[k] = isfinite(sw) ? sw : 0.0f;
        r->len_ref[k] = r->start_len[k];
        r->stuck_timer[k] = 0.0f;
        r->stuck[k] = 0U;
        r->swing_escape[k] = 0U;
        r->io.ctx->ref.leg_len[k] = r->start_len[k];
    }
    return;
#elif CHASSIS_STANDUP_EXTEND
    r->active = 1U;
    r->phase = FSM_RECOVERY_ALIGN; /* 摆正 -> 抬升 */
#else
    /* 台架调试: 不伸腿, 腿长参考锁在当前实测长度, 直接交给 LQR */
    r->ff_scale = 1.0f;
    for (k = 0; k < CHASSIS_LEG_NUM; ++k)
        r->io.ctx->ref.leg_len[k] = r->start_len[k];
    if (CHASSIS_LQR_ENABLE)
    {
        r->phase = FSM_RECOVERY_DONE;
        r->completed = 1U;
    }
    else
    {
        r->phase = FSM_RECOVERY_HOLD;
        r->active = 1U;
    }
#endif
}


/* Ground recovery uses principal swing angles for control; the estimator
 * separately tracks continuous hip rotation in the experimental path. */
#define FALL_PREP_SWING (-1.10f)
#define FALL_SHORT_LEN 0.21f /* 仿真轮体碰撞留量，待实测标定 */
#define FALL_SWING_RATE 3.14159265f
#define FALL_LEN_RATE 1.2f

static float fall_clamp(float x, float lo, float hi)
{
    return fmaxf(lo, fminf(hi, x));
}

static void fall_slew(float *ref, float target, float rate, float dt)
{
    *ref += fall_clamp(target - *ref, -rate * dt, rate * dt);
}

static int FsmRecovery_FallStep(FsmRecovery_t *r, ChassisCtx_t *ctx,
                                const ChassisDetect_t *detect, float dt)
{
    const SensorRaw_t *raw = r->io.raw;
    const ChassisEstimator_t *est = r->io.estimator;
    LegLengthCtrl_t *lc = r->io.leg_ctrl;
    ChassisVirtualInput_t *out = &ctx->input;
    float roll, pitch, up, target_swing[2], target_len[2];
    int i, invalid = 0;
    (void)detect;
    r->output_valid = 0U;
    memset(out, 0, sizeof(*out));
    if (!r->io.armed || !raw || !est || !lc || !r->io.balance || !r->io.hard_stop ||
        !r->io.handover || !r->io.observation)
        return 0;
    roll = raw->imu.roll;
    pitch = ctx->state.theta_b;
    invalid = !isfinite(roll) || !isfinite(pitch) || !isfinite(raw->imu.accel_b[2]) ||
              !isfinite(ctx->state.theta_b_dot) || !isfinite(ctx->state.s_dot) ||
              fabsf(ctx->state.theta_b_dot) > 12.566371f ||
              fabsf(ctx->state.s_dot) > 2.0f;
    for (i = 0; i < 4; ++i)
        if (!isfinite(est->joints.q_active[i]) ||
            !isfinite(est->joints.q_rate_active[i])) invalid = 1;
    for (i = 0; i < 3; ++i)
        if (!isfinite(raw->imu.gyro[i])) invalid = 1;
    for (i = 0; i < 2; ++i)
    {
        const LegState_t *leg = &est->joints.leg[i];
        if (!isfinite(leg->length) || !isfinite(leg->length_dot) ||
            !isfinite(leg->swing) || !isfinite(leg->swing_dot) ||
            leg->length < 0.075f || leg->length > LEG_KIN_LEN_MAX + 0.080f ||
            fabsf(leg->swing) > 3.141593f) invalid = 1;
    }
    if (invalid || (uint32_t)(r->io.now_ms-r->t0) > STANDUP_TIMEOUT_MS)
    {
        *r->io.hard_stop = 1U;
        lc->force[0] = lc->force[1] = 0.0f;
        return 0;
    }
    if (*r->io.hard_stop) return 0;
    r->phase_timer += dt;
    /* Raw body Z specific force is the documented turnover indicator. It is
     * affected by impacts, so stage transitions use the counter below. */
    up = raw->imu.accel_b[2] / 9.81f;
    if (r->phase == FSM_RECOVERY_FALL_INIT)
    {
        r->phase = up <= 0.4f ? FSM_RECOVERY_FALL_TURN_OVER : FSM_RECOVERY_FALL_YAW_FRONT;
        r->phase_timer = 0.0f;
    }
    if (r->phase == FSM_RECOVERY_FALL_TURN_OVER)
    {
        /* Experiment: extend both legs to the longest reference, then sweep
         * continuously in one direction. A bounded tracking lead prevents a
         * blocked leg from accumulating turns of position error. */
        target_swing[0] = target_swing[1] = 0.0f;
        target_len[0] = target_len[1] = LEG_KIN_LEN_MAX;
        if (est->joints.leg[0].length > 0.27f && est->joints.leg[1].length > 0.27f)
        {
            for (i = 0; i < 2; ++i)
            {
                r->stuck_timer[i] = fabsf(est->joints.leg[i].swing_dot) < 0.610865f ?
                    r->stuck_timer[i] + dt : 0.0f;
                if (r->stuck_timer[i] >= 0.6f)
                {
                    r->sweep_dir = -r->sweep_dir;
                    r->stuck_timer[0] = r->stuck_timer[1] = 0.0f;
                    r->fall_swing[0] = est->joints.leg[0].swing;
                    r->fall_swing[1] = est->joints.leg[1].swing;
                    break;
                }
            }
        }
        if (up > 0.4f)
            r->over_cnt = r->over_cnt < 100U ? r->over_cnt+1U : 100U;
        else
            r->over_cnt /= 2U;
        if (r->over_cnt >= 100U)
        {
            r->phase = FSM_RECOVERY_FALL_YAW_FRONT;
            r->phase_timer = 0.0f;
            r->over_cnt = 0U;
            for (i = 0; i < 2; ++i)
                r->fall_swing[i] = est->joints.leg[i].swing;
        }
    }
    else if (r->phase == FSM_RECOVERY_FALL_YAW_FRONT)
    {
        /* Chassis-only simulation has no gimbal actuator/feedback; this is
         * a placeholder, not proof that a physical turret is aligned. */
        r->phase = FSM_RECOVERY_FALL_SWING;
        r->phase_timer = 0.0f;
        target_swing[0] = target_swing[1] = FALL_PREP_SWING;
        target_len[0] = target_len[1] = LEG_KIN_LEN_MAX;
    }
    else if (r->phase != FSM_RECOVERY_FALL_LQR_CAPTURE)
    {
        target_swing[0] = target_swing[1] = r->phase == FSM_RECOVERY_FALL_SWING ? FALL_PREP_SWING : 0.0f;
        target_len[0] = target_len[1] = r->phase == FSM_RECOVERY_FALL_SWING ? LEG_KIN_LEN_MAX : FALL_SHORT_LEN;
        if (r->phase == FSM_RECOVERY_FALL_SWING)
        {
            for (i = 0; i < 2; ++i)
            {
                const LegState_t *leg = &est->joints.leg[i];
                if (!r->swing_escape[i])
                {
                    r->stuck_timer[i] = leg->length > 0.30f &&
                        fabsf(leg->swing_dot) < 0.2618f &&
                        fabsf(remainderf(leg->swing-FALL_PREP_SWING,6.28318531f)) > 0.1745f ?
                        r->stuck_timer[i] + dt : 0.0f;
                    if (r->stuck_timer[i] >= 0.6f) r->swing_escape[i] = 1U;
                }
                if (r->swing_escape[i] == 1U)
                {
                    target_len[i] = FALL_SHORT_LEN;
                    target_swing[i] = 3.14159265f;
                    if (fabsf(remainderf(leg->swing-3.14159265f,6.28318531f)) < 0.1745f)
                        r->swing_escape[i] = 2U;
                }
                if (r->swing_escape[i] == 2U &&
                    fabsf(remainderf(leg->swing-FALL_PREP_SWING,6.28318531f)) < 0.2618f)
                {
                    r->swing_escape[i] = 0U;
                    r->stuck_timer[i] = 0.0f;
                }
            }
        }
        else if (r->phase == FSM_RECOVERY_FALL_DRAW_BACK)
        {
            for (i = 0; i < 2; ++i)
            {
                const LegState_t *leg = &est->joints.leg[i];
                if (r->swing_escape[i] != 3U)
                {
                    r->stuck_timer[i] = fabsf(leg->length_dot) < 0.015f &&
                        fabsf(leg->swing_dot) < 0.15f && fabsf(leg->swing) > 0.3f ?
                        r->stuck_timer[i]+dt : 0.0f;
                    if (r->stuck_timer[i] > 0.6f) r->swing_escape[i] = 3U;
                }
                if (r->swing_escape[i] == 3U)
                {
                    target_len[i] = LEG_KIN_LEN_MAX;
                    if (fabsf(leg->swing) < 0.3f)
                    {
                        r->swing_escape[i] = 0U;
                        r->stuck_timer[i] = 0.0f;
                    }
                }
            }
        }
        if (r->phase == FSM_RECOVERY_FALL_SWING &&
            !r->swing_escape[0] && !r->swing_escape[1] &&
            fabsf(remainderf(est->joints.leg[0].swing-FALL_PREP_SWING,6.28318531f)) < 0.2618f &&
            fabsf(remainderf(est->joints.leg[1].swing-FALL_PREP_SWING,6.28318531f)) < 0.2618f &&
            raw->imu.tilt_valid && fabsf(pitch) < 1.2f && fabsf(roll) < 0.6f)
        {
            r->phase = FSM_RECOVERY_FALL_DRAW_BACK;
            r->phase_timer = 0.0f;
            target_swing[0] = target_swing[1] = 0.0f;
            target_len[0] = target_len[1] = FALL_SHORT_LEN;
        }
        if (up < 0.0f)
            r->over_cnt = r->over_cnt < 600U ? r->over_cnt+1U : 600U;
        else
            r->over_cnt = 0U;
        if (r->over_cnt >= 600U)
        {
            r->phase = FSM_RECOVERY_FALL_TURN_OVER;
            r->phase_timer = 0.0f;
            r->over_cnt = 0U;
        }
    }
    /* Capture in the existing full-state LQR once inside its local basin.
     * Leg/world-angle PD alone has no horizontal velocity feedback and cannot
     * settle a freely standing inverted pendulum. This is still Recovery:
     * Mature admission below independently requires both wheels to bear load. */
    if (r->phase == FSM_RECOVERY_FALL_DRAW_BACK && raw->imu.tilt_valid && up > 0.4f &&
        detect && detect->on_ground[0] && detect->on_ground[1] && fabsf(ctx->state.s_dot) < 0.5f &&
        fabsf(pitch) < 0.45f && fabsf(roll) < 0.3491f && fabsf(ctx->state.theta_b_dot) < 6.0f &&
        fabsf(est->joints.leg[0].swing) < 0.2618f &&
        fabsf(est->joints.leg[1].swing) < 0.2618f &&
        fabsf(est->joints.leg[0].length-FALL_SHORT_LEN) < 0.05f &&
        fabsf(est->joints.leg[1].length-FALL_SHORT_LEN) < 0.05f &&
        fabsf(est->joints.leg[0].length-est->joints.leg[1].length) < 0.04f)
    {
        r->phase = FSM_RECOVERY_FALL_LQR_CAPTURE;
        r->phase_timer = 0.0f;
        BalanceControl_Init(r->io.balance);
        ctx->ref.position_ref = ctx->state.s;
        ctx->ref.yaw_ref = ctx->state.phi;
    }
    if (r->phase == FSM_RECOVERY_FALL_LQR_CAPTURE)
    {
        float lengths[2] = {est->joints.leg[0].length,est->joints.leg[1].length};
        float unused;
        LQRTrim_Get(lengths[0],lengths[1],&ctx->ref.pitch,&unused);
        LQRTrimLegs_Get(lengths[0],lengths[1],ctx->ref.leg_swing);
        LQRSupport_Get(lengths[0],lengths[1],lc->support_trim);
        ctx->ref.pitch_dot = 0.0f;
        ctx->ref.speed_ref = 0.0f;
        ctx->ref.yaw_rate_ref = 0.0f;
        ctx->ref.leg_swing_dot[0] = ctx->ref.leg_swing_dot[1] = 0.0f;
        ctx->ref.gain_mask = 0x3ffU;
        r->io.balance->speed_err_limit = 1.0f;
        BalanceControl_SetIntegralEnabled(r->io.balance,0U);
        if (BalanceControl_Update(r->io.balance,&ctx->state,&ctx->ref,lengths,out) != 0)
        {
            *r->io.hard_stop = 1U;
            memset(out, 0, sizeof(*out));
            lc->force[0] = lc->force[1] = 0.0f;
            return 0;
        }
        lc->gravity_scale = 1.0f;
        lc->body_pitch = pitch;
        lc->damp = 120.0f;
        lc->extend_assist = lc->breakaway = lc->vel_ref = 0.0f;
        for (i = 0; i < 2; ++i)
        {
            float diff = fall_clamp(0.04f*roll+0.004f*raw->imu.gyro[0],-0.025f,0.025f);
            fall_slew(&r->len_ref[i],0.19f,FALL_LEN_RATE*0.25f,dt);
            ctx->ref.leg_len[i] = r->len_ref[i];
            if ((r->io.tick % 2U) == 0U)
                LegLengthCtrl_Update(lc,i,&est->joints.leg[i],
                    r->len_ref[i]+(i == LEG_SIDE_LEFT ? -diff : diff),0.002f);
        }
    }
    else
    {
    lc->body_pitch = pitch;
    lc->gravity_scale = up > 0.0f ? 1.0f : 0.0f;
    lc->extend_assist = 0.0f;
    lc->breakaway = 0.0f;
    lc->vel_ref = 0.0f;
    lc->damp = r->phase == FSM_RECOVERY_FALL_TURN_OVER ? 200.0f : 80.0f;
    for (i = 0; i < 2; ++i)
    {
        const LegState_t *leg = &est->joints.leg[i];
        float err;
        if (r->phase == FSM_RECOVERY_FALL_TURN_OVER)
        {
            /* Do not sweep until both legs are nearly extended. */
            if (est->joints.leg[0].length > 0.27f && est->joints.leg[1].length > 0.27f)
                r->fall_swing[i] += (float)r->sweep_dir * 0.8f * dt;
            err = remainderf(r->fall_swing[i]-leg->swing,6.28318531f);
            err = fall_clamp(err,-0.35f,0.35f);
            r->fall_swing[i] = leg->swing + err;
        }
        else
        {
            float target = r->fall_swing[i] + remainderf(target_swing[i]-r->fall_swing[i],6.28318531f);
            fall_slew(&r->fall_swing[i],target,
                      r->phase == FSM_RECOVERY_FALL_DRAW_BACK ? 3.4906585f : FALL_SWING_RATE,dt);
            err = remainderf(r->fall_swing[i]-leg->swing,6.28318531f);
        }
        fall_slew(&r->len_ref[i],target_len[i],
                  r->phase == FSM_RECOVERY_FALL_TURN_OVER ? 0.04f : FALL_LEN_RATE,dt);
        ctx->ref.leg_len[i] = r->len_ref[i];
        out->leg_torque[i] = fall_clamp(60.0f*err
                                       -(r->phase == FSM_RECOVERY_FALL_TURN_OVER ? 8.0f : 16.0f)
                                        *(leg->swing_dot-(r->phase == FSM_RECOVERY_FALL_TURN_OVER ? 0.0f : ctx->state.theta_b_dot)),-20.0f,20.0f);
        if ((r->io.tick % 2U) == 0U)
        {
            LegLengthCtrl_Update(lc,i,leg,r->len_ref[i],0.002f);
            /* Recovery-only unloaded leg: feedback on the instantaneous
             * measured rate to brake continuously, including during swing. */
            if (r->phase == FSM_RECOVERY_FALL_TURN_OVER || r->phase == FSM_RECOVERY_FALL_SWING)
                lc->force[i] = fall_clamp(600.0f*(r->len_ref[i]-leg->length)
                                          -350.0f*leg->length_dot + 10.0f
                                          -2000.0f*fmaxf(leg->length-0.325f,0.0f),
                                          -100.0f,100.0f);
            else if (r->phase == FSM_RECOVERY_FALL_DRAW_BACK)
                lc->force[i] = fall_clamp(2000.0f*(r->len_ref[i]-leg->length)
                                          -100.0f*leg->length_dot, -100.0f,
                                          r->swing_escape[i] == 3U ? 100.0f : 0.0f);
        }
        out->wheel_torque[i] = 0.0f;
    }
    }
    /* Require convergence before changing the reference generator to Mature. */
    {
        int stable = r->phase == FSM_RECOVERY_FALL_LQR_CAPTURE &&
            fabsf(pitch-ctx->ref.pitch) < 0.07f &&
            fabsf(ctx->state.theta_b_dot) < 0.4f && fabsf(ctx->state.s_dot) < 0.10f &&
            fabsf(roll) < 0.08f &&
            StandupHandover_Ready(r->io.handover,r->io.observation);
        for (i = 0; i < 2; ++i)
            if (fabsf(est->joints.leg[i].swing-ctx->ref.leg_swing[i]) > 0.08f ||
                fabsf(est->joints.leg[i].swing_dot) > 0.5f ||
                fabsf(est->joints.leg[i].length_dot) > 0.04f) stable = 0;
        r->stable_cnt = stable ? r->stable_cnt+1U : 0U;
    }
    if (r->stable_cnt >= 200U)
    {
        float startup[4] = {out->wheel_torque[0],out->wheel_torque[1],
                            out->leg_torque[0],out->leg_torque[1]};
        StandupHandover_Start(r->io.handover,r->io.observation,startup);
        r->phase = FSM_RECOVERY_DONE;
        r->active = 0U;
        r->completed = 1U;
        r->output_valid = 1U;
        return 1;
    }
    r->output_valid = 1U;
    return 0;
}

int FsmRecovery_Step(FsmRecovery_t *r, ChassisCtx_t *ctx,
                     const ChassisDetect_t *detect, float dt)
{
    const SensorRaw_t *raw;
    const ChassisEstimator_t *estimator;
    LegLengthCtrl_t *leg_ctrl;
    BalanceControl_t *balance;
    float leg_len[CHASSIS_LEG_NUM];
    ChassisVirtualInput_t out;
    int i;

    (void)detect;
    if (r == 0 || ctx == 0)
        return 1;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    r->completed = 0U;
    r->output_valid = 0U;

    if (!r->io.armed)
    {
#if CHASSIS_STANDUP_IN_RECOVERY
        /* 新布局: 控制不可用即视为本轮手势结束, 下次使能重新锁存位姿。 */
        r->run_started = 0U;
        r->active = 0U;
#else
        /* 旧布局 (台架对照 HEAD): 单个反馈/使能抖动不清起身相位,
         * 恢复后从原阶段继续, 避免每次都回到 ALIGN 重新摆正。 */
#endif
        return 0;
    }
    if (!r->run_started)
        FsmRecovery_Enter(r, ctx);
    r->time += dt;
    r->total_time += dt;

    /* 首次 arm: 超时从这一刻开始算, 不能带上电待命的时间 */
    if (r->io.armed && !r->armed_prev)
        r->t0 = r->io.now_ms;
    r->armed_prev = r->io.armed;
    if (r->phase == FSM_RECOVERY_DONE)
    {
        r->completed = 1U;
        return 1;
    }
    if (r->seq_fall)
        return FsmRecovery_FallStep(r, ctx, detect, dt);
    if (!r->io.armed || r->io.hard_stop == 0 ||
        r->io.raw == 0 || r->io.estimator == 0 || r->io.leg_ctrl == 0 ||
        r->io.balance == 0 || r->io.observation == 0 || r->io.handover == 0)
        return 0;

    raw = r->io.raw;
    estimator = r->io.estimator;
    leg_ctrl = r->io.leg_ctrl;
    balance = r->io.balance;
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        leg_len[i] = estimator->joints.leg[i].length;

    /* 恢复期间 FaultDetect 关闭 (PDF 11.2), 保留原起身分支的致命判据。
     * 角度/角速度超限要求连续 3 拍确认: 单拍运动学毛刺 (编码器丢圈/回绕)
     * 不再直接锁死硬停; 非有限状态仍然立即硬停。 */
    {
        static uint16_t fatal_cnt;
        uint8_t nonfinite = (!isfinite(ctx->state.s) || !isfinite(ctx->state.s_dot) ||
                             !isfinite(ctx->state.phi) || !isfinite(ctx->state.theta_b)) ? 1U : 0U;
        uint8_t over = (fabsf(ctx->state.theta_l[0]) > 45.0f * RECOVERY_DEG2RAD ||
                        fabsf(ctx->state.theta_l[1]) > 45.0f * RECOVERY_DEG2RAD ||
                        fabsf(ctx->state.theta_b_dot) > 4.0f * 3.14159265f) ? 1U : 0U;
        if (nonfinite)
        {
            *r->io.hard_stop = 1U;
        }
        else if (over)
        {
            if (fatal_cnt < 5U)
                fatal_cnt++;
            if (fatal_cnt >= 3U)
                *r->io.hard_stop = 1U;
        }
        else
        {
            fatal_cnt = 0U;
        }
    }

    memset(&out, 0, sizeof(out));

    if (r->active)
    {
        uint32_t su_now = r->io.now_ms;
        float roll_now = raw->imu.roll;
        int stbl = 1;
        /* 水平速度硬保护: 起身过程中车体基本不该有速度 (正常 <0.1m/s,
         * 后滑实测 0.25m/s 已算异常)。主判据 = 估计车体速度 s_dot
         * (KF: IMU 加速度预测 + 已修正 relative 符号的轮速里程计 +
         * 滑移 trust), 台架轮子打滑/空转不会误触发。轮速只保留
         * 0.6m/s 绝对兜底, 防止真跑飞时 KF 还没跟上。 */
        {
            float v_l = raw->wheel_omega[0] *
                        WHEEL_DIR_SIGN_LEFT * MODEL_R_WHEEL;
            float v_r = raw->wheel_omega[1] *
                        WHEEL_DIR_SIGN_RIGHT * MODEL_R_WHEEL;
            float v_ground = 0.5f * (v_l + v_r);
            float v_body = ctx->state.s_dot;
            r->v_ground = v_ground;
            r->v_body = v_body;
            r->w_l = raw->wheel_omega[0];
            r->w_r = raw->wheel_omega[1];
            /* 主判据: 估计车体速度 s_dot (KF 融合, relative 符号已修正)。
             * 台架上轮子会打滑/空转, 轮速本身不代表车的速度 —— 实测
             * 车已稳住, 轮速抖到 0.36m/s 就把全车失能了。
             * 轮速保留 0.6m/s 绝对兜底: 真跑飞时 KF 可能还没跟上。 */
#if STANDUP_SPEED_GUARD
            if (isfinite(v_body) && fabsf(v_body) > STANDUP_SPEED_STOP)
            {
                *r->io.hard_stop = 1U;
            }
            if (isfinite(v_ground) &&
                fabsf(v_ground) > STANDUP_SPEED_WHEEL_STOP)
            {
                *r->io.hard_stop = 1U;
            }
#endif
            /* 记录本次起身两腿中的最大腿长 (峰值), 用来看实际伸到多高 */
            {
                float l0 = estimator->joints.leg[0].length;
                float l1 = estimator->joints.leg[1].length;
                float lm = 0.0f;
                if (isfinite(l0)) lm = l0;
                if (isfinite(l1) && l1 > lm) lm = l1;
                if (lm > r->len_max) r->len_max = lm;
            }
        }
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            const LegState_t *leg = &estimator->joints.leg[i];
            if (!isfinite(leg->swing) || fabsf(leg->swing) > 0.10f ||
                fabsf(leg->swing_dot) > 3.00f)
                stbl = 0;
        }
        if (fabsf(ctx->state.theta_b) > 0.20f ||
            fabsf(ctx->state.theta_b_dot) > 1.00f)
            stbl = 0;
        if (!isfinite(roll_now) ||
            fabsf(roll_now) > 20.0f * 0.017453292519943295f)
            stbl = 0;
        /* 对称姿态门 (2026-12-08): 两腿摆角差 <=2°、腿长差 <=10mm,
         * 否则一直留在 phase 0 摆正, 不伸腿. 起始姿态很偏时 (比如
         * 右腿 -35°) 先把它拉回对称, 没到就不许开始.
         * 该门不在台架基线 HEAD 里; CHASSIS_STANDUP_SYMMETRY_GATE=0 时关闭,
         * 恢复"每条腿各自到竖直即可"的老行为。 */
#if CHASSIS_STANDUP_SYMMETRY_GATE
        {
            float sw0 = estimator->joints.leg[0].swing;
            float sw1 = estimator->joints.leg[1].swing;
            float ln0 = estimator->joints.leg[0].length;
            float ln1 = estimator->joints.leg[1].length;
            if (!isfinite(sw0) || !isfinite(sw1) ||
                !isfinite(ln0) || !isfinite(ln1) ||
                fabsf(sw0 - sw1) > 0.035f ||
                fabsf(ln0 - ln1) > 0.010f)
                stbl = 0;
        }
#endif

        if (r->phase == FSM_RECOVERY_ALIGN)
        {
            /* 必须先把两条腿摆正且对称 (单腿 |θ|<5.7°, 两腿差<=2°,
             * 腿长差<=10mm, 速率<0.5) 并保持 0.2s, 才允许进入伸腿。
             * 摆角没复位就伸腿, 腿长-摆角耦合会把摆角越推越偏,
             * 交接时 LQR 根本接不住。 */
            if (stbl)
            {
                if (r->stable_cnt < 200U)
                    r->stable_cnt++;
            }
            else
            {
                r->stable_cnt = 0U;
            }
#if !STANDUP_SWING_ONLY
            if (r->stable_cnt >= 200U)
                r->phase = FSM_RECOVERY_RAISE;
#endif
        }
        /* 保持抬升控制直到双轮承重确认，不先切到弱摆角/低支撑力的
         * 独立 phase 2。交接在本拍起身输出算完后启动。 */
        /* 未完成起身/承重交接超过 STANDUP_TIMEOUT_MS 则锁存失能。
         * 不因达到腿长门限绕过超时；swing-only 调试不受此限制。 */
#if !STANDUP_SWING_ONLY
        if ((uint32_t)(su_now - r->t0) > STANDUP_TIMEOUT_MS)
        {
            *r->io.hard_stop = 1U;
        }
#endif
    }
    /* 腿长参考: 摆正阶段 = 入口 + 5mm; 抬升阶段 = LEG_NOMINAL。
     * 限速 LEG_RAISE_RATE, 防止参考阶跃。
     * 抬升中摆角必须夹住: 腿长-摆角强耦合(∂θ/∂q_rear≈0.57), 摆角一旦
     * 超过 ~20° 机构会翻过死点, 实测左腿冲到 421mm/摆角 −74° 后故障。
     * 任一腿 |摆角| > 12° 时暂停伸腿(参考停在实测值), 等能量整形把摆角
     * 拉回来再继续。 */
    {
        int swing_ok = 1;
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            float sw = estimator->joints.leg[i].swing;
            if (!isfinite(sw) || fabsf(sw) > 12.0f * 0.017453292519943295f)
                swing_ok = 0;
        }
        if (r->phase == FSM_RECOVERY_RAISE)
            r->swing_ok = swing_ok;
    }
    if (r->active || !CHASSIS_LQR_ENABLE)
    {
        const float slew = LEG_RAISE_RATE * dt;
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            float ref = r->len_ref[i];
            float desired;
            if (r->phase == FSM_RECOVERY_HOLD)
            {
                /* LQR 关闭的调试保持: 腿长锁到 LEG_NOMINAL */
                desired = LEG_NOMINAL;
            }
            else if (r->active)
            {
                /* 竖直投影: 控制的是腿的竖直高度 h = l·cosθ。
                 * 摆正阶段 h 保持入口值, 腿摆回 0° 时腿长参考
                 * h/cosθ 随之缩短, 车体高度不动; 抬升阶段 h 按
                 * LEG_RAISE_RATE 爬到 STANDUP_H_TARGET (默认 190mm), 再折成腿长。
                 * 这样摆角变化不会把车体高度带跑。 */
                float sw = estimator->joints.leg[i].swing;
                float ct;
                float h_tgt;
                if (!isfinite(sw)) sw = 0.0f;
                if (r->phase == FSM_RECOVERY_ALIGN)
                {
#if CHASSIS_STANDUP_SYMMETRY_GATE
                    h_tgt = r->h0_sym; /* 两腿共同高度, 主动拉平腿长差 */
#else
                    h_tgt = r->h0[i];  /* HEAD: 每条腿保持自己的入口高度 */
#endif
                }
                else if (!r->swing_ok)
                {
                    h_tgt = r->h_ref[i]; /* 摆角超限: 高度保持 */
                }
                else
                {
                    r->h_ref[i] += slew;
                    if (r->h_ref[i] > STANDUP_H_TARGET)
                        r->h_ref[i] = STANDUP_H_TARGET;
                    h_tgt = r->h_ref[i];
                }
                ct = cosf(sw);
                if (ct < 0.5f) ct = 0.5f;
                desired = h_tgt / ct;
            }
            else
            {
                desired = LEG_NOMINAL;
            }
            /* 腿长参考统一限速, 防止摆角变化把参考阶跃 */
            if (desired > ref + slew)
                ref += slew;
            else if (desired < ref - slew)
                ref -= slew;
            else
                ref = desired;
            if (ref < LEG_KIN_LEN_MIN) ref = LEG_KIN_LEN_MIN;
            if (ref > LEG_KIN_LEN_MAX) ref = LEG_KIN_LEN_MAX;
            r->len_ref[i] = ref;
            ctx->ref.leg_len[i] = ref;
        }
    }
    /* 重力前馈: 必须与起身阶段同相位, 不能固定 1。
     * - 摆正阶段(phase 0): 腿在摆动、车体由架子承载, 前馈 = 0。
     *   否则腿长方向的 80N 力会通过机构耦合进摆角, 激励振荡,
     *   还可能把车提前顶离架子, 轮子失去附着 -> 打滑;
     * - 抬升阶段(phase 1): 按实测腿长进度 0->1 线性增大, 与伸腿同相位;
     * - 站立/LQR 阶段: 1。
     * 过冲保护用连续衰减(超参考 0~30mm 线性降到 0), 不能用开关式,
     * 否则前馈通断会激励出低频振荡。 */
    {
        float ff = 1.0f;
        if (r->active)
        {
            if (r->phase == FSM_RECOVERY_ALIGN)
            {
                ff = 0.0f;
            }
            else
            {
                /* 抬升阶段前馈给满 (托住车重)。折叠段的突破靠
                 * r->break_scale, 不靠这里。按误差门控会让
                 * 前馈随误差缩小而衰减, 腿在 158~160mm 就顶不上去了
                 * (实测误差 12mm 时只剩 26N)。 */
                ff = 1.0f;
            }
        }
        r->ff_scale = ff; /* 调试可见 */
        /* 过冲保护对 LQR 阶段同样生效: 长腿时(接近全伸)满前馈 80N
         * 会让腿缓慢外伸 30~40mm 再回收(仿真实测 l=0.32 时冲到 0.358),
         * 实车会撞机械限位。腿长超过参考就连续衰减前馈把它压住。
         * 起身阶段收紧到 10mm: 实测前馈 79N 在参考 187mm 处仍把腿
         * 继续顶到 196mm, 机构在 190mm 以上摆角会发散/折叠。 */
        if (ff > 0.0f)
        {
            float over_range = (r->active && r->phase == FSM_RECOVERY_RAISE)
                                   ? 0.010f : 0.030f;
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                float over = estimator->joints.leg[i].length -
                             ctx->ref.leg_len[i];
                if (over > 0.0f)
                {
                    float sc = 1.0f - over / over_range;
                    if (sc < 0.0f) sc = 0.0f;
                    if (sc < ff) ff = sc;
                }
            }
        }
        /* 总系数: phase 0 = 0, 抬升/保持 = STANDUP_GRAVITY_FF_SCALE。
         * 不能乘 chassis_gravity_ff_scale: 该全局默认 0, 只能由
         * Ozone/USB 设置, USB 不通时起身就完全没有前馈。 */
        leg_ctrl->gravity_scale = ff * STANDUP_GRAVITY_FF_SCALE;
    }
    /* 抬升/保持阶段伸展助力: 车重完全压到腿上后, 位置环在最后
     * 几毫米只有几牛的余量, 顶不过关节摩擦/车重, 腿会停住。
     * 保持阶段也必须保留: 实测 phase 2 一关助力, 腿就从 165 掉到
     * 155 静止 (参考 170), 车体始终起不来。 */
    leg_ctrl->extend_assist =
        (r->phase == FSM_RECOVERY_RAISE)
            ? 1.0f : 0.0f;
    /* 抬升阶段执行路径: 实车验证过的是 位置PID + 重力前馈 + 突破力 +
     * 伸展助力 的组合 (曾实测把腿顶到 187~196mm 并离架)。
     * 速度环 (vel_ref>0) 只在仿真里验证过: 实车积分限幅 60N/腿 < 车重
     * 158N/2, 没有前馈时根本顶不起车; 有前馈时积分又会在被架住期间
     * 涨满, 离架瞬间弹出去。2026-12-06 实车实测卡在 150mm 后 15s 超时,
     * 故默认关闭, 保留代码供以后在前馈可靠时再启用。 */
#if STANDUP_USE_VELOCITY_LOOP
    leg_ctrl->vel_ref =
        (r->active && r->phase == FSM_RECOVERY_RAISE) ? LEG_RAISE_RATE : 0.0f;
#else
    leg_ctrl->vel_ref = 0.0f;
#endif
    /* 腿长 PID 与 DM 反馈同为 500Hz; 1kHz 调用会让 D 项在两次相同
     * 测量之间跳变, 引起高频振荡 */
    if ((r->io.tick % 2U) == 0U && (r->active || !CHASSIS_LQR_ENABLE))
    {
        float roll_off[CHASSIS_LEG_NUM] = {0.0f, 0.0f};
        float roll = raw->imu.roll;
        float roll_rate = raw->imu.gyro[0];
        /* roll 差动调平: 以偏移量叠加到腿长参考, 不改基准参考 */
        if (isfinite(roll) && isfinite(roll_rate))
        {
            /* roll 差动腿长: 加大权限与阻尼 (原来 0.40/±35mm 实测
             * 起身时左右晃)。0.8 m/rad -> 每度 roll 差动约 14mm,
             * 阻尼 0.06 抑制晃动, 限幅 ±50mm (约 3.5°)。 */
            float d = STANDUP_ROLL_KP * roll + STANDUP_ROLL_KD * roll_rate;
            if (d > STANDUP_ROLL_MAX) d = STANDUP_ROLL_MAX;
            if (d < -STANDUP_ROLL_MAX) d = -STANDUP_ROLL_MAX;
            roll_off[LEG_SIDE_LEFT] = -d;
            roll_off[LEG_SIDE_RIGHT] = +d;
        }
        /* 突破推力: 折叠段(约 130~165mm)静摩擦 >90N, 而位置环 Kp=400
         * 在 20mm 误差时只有 8N, 顶不动; 这里叠加一个恒定的突破推力。
         * 关键: 静摩擦一旦破, 阻力骤降, 95N 若继续顶, 腿会以远高于
         * 参考斜坡(30mm/s)的速度冲出去, 撞上速度保护/超调保护被清零,
         * 力重建后再冲 -> 0↔225N 的粘滑极限环 (实测 145~158mm 反复
         * 震荡)。所以腿一旦真的动起来(滤波速率 >30mm/s)就认定静摩擦
         * 已破, 40ms 内把突破力撤干净, 交给重力前馈+PID 继续伸腿;
         * 速率回落到 8mm/s 以下才重新缓慢加载 (0.67s), 形成滞环。 */
        {
            float l_avg = 0.5f * (estimator->joints.leg[0].length +
                                  estimator->joints.leg[1].length);
            float err_avg = 0.5f *
                ((ctx->ref.leg_len[0] - estimator->joints.leg[0].length) +
                 (ctx->ref.leg_len[1] - estimator->joints.leg[1].length));
            float rate_max;
            int moving;
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                float ld = estimator->joints.leg[i].length_dot;
                if (isfinite(ld))
                    r->len_rate_f[i] +=
                        (ld - r->len_rate_f[i]) * (0.002f / 0.022f);
            }
            rate_max = fmaxf(fabsf(r->len_rate_f[0]),
                             fabsf(r->len_rate_f[1]));
            if (!isfinite(rate_max))
                rate_max = 0.0f;
            if (rate_max > 0.030f)
                r->break_moving = 1U;
            else if (rate_max < 0.008f)
                r->break_moving = 0U;
            moving = r->break_moving;
            /* 接近目标(165mm)就提前撤力, 交接 LQR 前必须撤干净:
             * 否则 LQR 接管后残余推力会继续顶腿 (实测左腿冲到 307mm)。 */
            int need = r->active && (r->phase == FSM_RECOVERY_RAISE) &&
                       isfinite(l_avg) && isfinite(err_avg) &&
                       l_avg < 0.165f && err_avg > 0.005f && !moving;
            if (need)
                r->break_scale += 0.0030f;   /* 约 0.67s 加到满 */
            else if (moving && r->active)
                r->break_scale -= 0.0500f;   /* 破静摩擦: ~40ms 撤完 */
            else if (r->active)
                r->break_scale -= 0.0040f;   /* 交接前: 约 0.5s 撤完 */
            else
                r->break_scale -= 0.0100f;   /* 已交接: 立即撤 */
            if (r->break_scale > 1.0f) r->break_scale = 1.0f;
            if (r->break_scale < 0.0f) r->break_scale = 0.0f;
            leg_ctrl->breakaway = 95.0f * r->break_scale;
        }
        /* 起身阶段阻尼当前为 40 N·s/m，与 dbbe13e 台架基线相同。
         * 曾讨论按承重估算提高到约 100，但当前代码没有采用该值。
         * 阻尼项使用腿长速率低通值，滤波时间常数见 LegLengthCtrl_Update。 */
        leg_ctrl->damp = 40.0f;
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
            LegLengthCtrl_Update(leg_ctrl, i,
                                 &estimator->joints.leg[i],
                                 ctx->ref.leg_len[i] + roll_off[i],
                                 0.002f);
        /* 左右腿长差保护: 伸腿时一条腿被架空会先冲出去 (实测右腿
         * 30ms 内比左腿多走 19mm, 最后冲到 167mm 摆角 -40°)。
         * 超前超过 25mm 就撤掉超前腿的外推力, 等另一条腿跟上,
         * 而不依赖两个独立 PID 各自的积分把腿拉回来。
         * 注意不能收得太紧: 一条腿助力不足/被架住时, 强制等它会让
         * 车体一直离不了架; 交接判据已按论文允许两腿差 40mm、用平均
         * 腿长接管, 这里只做防"单腿冲出去"的粗保护。 */
        {
            float dl = estimator->joints.leg[0].length -
                       estimator->joints.leg[1].length;
            /* 连续衰减 (2026-12-08): 15mm->30mm 线性把超前腿的力
             * 降到 0, 不再 25mm 一刀切到 0 (避免腿长/力突然掉).
             * 超过 30mm 才清积分. */
            if (dl > 0.015f && leg_ctrl->force[0] > 0.0f)
            {
                float sc = (0.030f - dl) / (0.030f - 0.015f);
                if (sc < 0.0f) sc = 0.0f;
                leg_ctrl->force[0] *= sc;
                if (dl > 0.030f)
                    PIDReset(&leg_ctrl->pid[0]);
            }
            if (dl < -0.015f && leg_ctrl->force[1] > 0.0f)
            {
                float sc = (0.030f + dl) / (0.030f - 0.015f);
                if (sc < 0.0f) sc = 0.0f;
                leg_ctrl->force[1] *= sc;
                if (dl < -0.030f)
                    PIDReset(&leg_ctrl->pid[1]);
            }
        }
        /* 抬升阶段摆角超限保护: 只暂停腿长参考还不够——速度环仍会按
         * 30mm/s 继续顶腿, 腿长方向的力经雅可比耦合进摆角, 摆角一旦
         * 冲过死点机构就翻过去 (实测左腿 421mm/摆角 -74° 后故障)。
         * 这里直接撤掉向外的推力并清速度环积分; 向里收的力不限制。 */
        if (r->active && r->phase == FSM_RECOVERY_RAISE && !r->swing_ok)
        {
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                if (leg_ctrl->force[i] > 0.0f)
                    leg_ctrl->force[i] = 0.0f;
                leg_ctrl->vel_integ[i] = 0.0f;
            }
        }
        /* 摆正阶段(phase 0)腿悬空在台架上, 不承重。腿长环 Kp=2000 是按
         * 承重工况整定的, 悬空时一个 5mm 参考误差就会把力打到 ±80N 并
         * 来回振荡, 这个力经雅可比耦合进摆角, 把能量整形的 +6.8N·m 摆矩
         * 抵消掉, 腿卡在 -6° 摆不过竖直。摆正阶段腿长只许"轻持", 限幅
         * ±25N, 抬升阶段(phase 1)才放开到 130N 去顶车。 */
        if (r->active && r->phase == FSM_RECOVERY_ALIGN)
        {
            /* phase 0 摆正: 限力 ±50N。
             * 原为 ±8N, 压不住摆矩经雅可比耦合到腿长方向的扰动
             * (实测 147->212mm/-30° 过死点)。摆矩限幅提到 6N·m 后
             * 折算 ~40N, 腿长环要留足余量; 50N/腿=100N < 车重 158N,
             * 不会把车顶离台架。承重后的缓交不再撤掉支撑力。 */
            const float lim = 50.0f;
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                float f = leg_ctrl->force[i];
                if (f > lim) f = lim;
                if (f < -lim) f = -lim;
                leg_ctrl->force[i] = f;
            }
        }
    }
    if (r->active || !CHASSIS_LQR_ENABLE)
    {
        /* 起身/调试阶段: 腿长环伸腿 + 摆角保持在 0°(竖直)。
         * 轮子要跟着摆角一起转: 腿往后摆时轮子往后滚, 否则轮子被
         * 地面/抱死挡住, 腿根本摆不动。用一个和摆角误差同向的
         * 小轮矩做跟随(正的 u 为前进, 所以取负号)。
         * 注意: 必须把 safe 置 0, 否则 MotorSafeHold 会把力矩清零。 */
        memset(&out, 0, sizeof(out));
        if ((r->io.tick % 2U) == 0U)
        {
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                const LegState_t *leg = &estimator->joints.leg[i];
                float l = leg->length, th = leg->swing, thd = leg->swing_dot;
                float m_leg = (i == LEG_SIDE_LEFT) ? MODEL_M_LEG_L
                                                   : MODEL_M_LEG_R;
                float th_w, thd_w, Iw, J_leg, mgl, E;
                float m_theta;
                if (!isfinite(l) || l < 0.05f)
                {
                    r->m_theta[i] = 0.0f;
                    continue;
                }
                if (!isfinite(th)) th = 0.0f;
                if (!isfinite(thd)) thd = 0.0f;
                /* 能量整形 (修正版, 讲义式151):
                 * - 腿挂在会俯仰的车体上, 势能必须用**世界系角**
                 *   θ_w = θ_leg − θ_b。之前用机体坐标 θ_leg, 车体一
                 *   俯仰 E/E* 就算错, 泵进去的能量不对;
                 * - 动能加上轮子自身转动惯量 I_w = ½·m_w·r²;
                 * - τ = −k(E−E*)·θ̇_w, 另加阻尼与近直立回中 PD;
                 * - pitch 的反作用由轮子俯仰环接住 (相外环)。
                 * 死点注意: θ_w/l 在拟合域外不可信, 由摆角暂停、
                 * 关节域特判和摆角回中兜底。 */
                th_w = th - ctx->state.theta_b;
                thd_w = thd - ctx->state.theta_b_dot;
                Iw = 0.5f * MODEL_M_WHEEL * 0.0735f * 0.0735f;
                J_leg = (m_leg * 0.6f + MODEL_M_WHEEL) * l * l + Iw;
                mgl = (m_leg * 0.5f + MODEL_M_WHEEL) * 9.81f * l;
                if (r->active && r->phase == FSM_RECOVERY_ALIGN)
                {
                    /* 摆正阶段只用 PD, 且必须温和: 此时腿在台架上
                     * 基本不受力, 400 增益配 ±35N·m 限幅会把 5° 的
                     * 初始摆角打成高频振荡。降到 120 / ±10N·m。 */
                    m_theta = STANDUP_ALIGN_KP * (0.0f - th_w) - STANDUP_ALIGN_KD * thd_w;
                }
                else
                {
                    E = 0.5f * J_leg * thd_w * thd_w + mgl * cosf(th_w);
                    m_theta = -60.0f * (E - mgl) * thd_w - 4.0f * thd_w;
                    if (fabsf(th_w) < 0.80f)
                        m_theta += 400.0f * (0.0f - th_w) - 6.0f * thd_w;
                }
                /* 静摩擦前馈: 小角度 PD 被关节静摩擦吃掉, 腿停在
                 * 差 1~2° 的位置。误差超过 0.6° 时叠加 2.5 N·m。 */
                {
                    float stic = (r->active && r->phase == FSM_RECOVERY_ALIGN)
                                     ? STANDUP_ALIGN_STICTION : 2.5f;
                    if (th_w > 0.01f)
                        m_theta -= stic;
                    else if (th_w < -0.01f)
                        m_theta += stic;
                }
                /* 摆矩限幅: 摆正阶段 6N·m; 抬升/保持阶段 20N·m。
                 * 折叠位(147mm)腿长方向杠杆约 0.15m/rad, 1N·m 摆矩
                 * 折算 6~7N 腿长等效力, 6N·m 约合 40N, 腿长环 50N 能压住。
                 * 实测 10N·m 会把腿长泵长过死点 (→~65N 扰动压不住);
                 * 3N·m 又刚好卡在关节静摩擦(折算约 3N·m)上推不动摆角。
                 * 6N·m 在两者之间: 能破静摩擦, 腿长环也压得住。 */
                {
                    float m_lim = (r->active && r->phase == FSM_RECOVERY_ALIGN)
                                      ? STANDUP_ALIGN_MAX : 20.0f;
                    if (m_theta > m_lim) m_theta = m_lim;
                    if (m_theta < -m_lim) m_theta = -m_lim;
                }
                r->m_theta[i] = m_theta;
            }
        }
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
            out.leg_torque[i] = r->m_theta[i];
        /* 起身阶段轮子扭矩 = 腿力水平分量前馈 + 姿态 PD。
         * 伸腿时腿力 F 在摆角 θ 下对车体的水平分力 = F·sinθ
         * (θ>0 腿在后, 分力向前推车体; θ<0 腿在前, 向后推)。
         * 轮子要在地面产生相反的力把车体钉住: 正轮矩=前进→地面反力
         * 向前, 所以 τ = -R·F·sinθ。
         * 姿态项 -(Kp·θ_b + Kd·θ̇_b): +轮矩→抬头, 抬头需要负轮矩。
         * 不用 LQR 的位置/速度通道: 那两个环只在车体自由(倒立摆)时
         * 成立, 台架上俯仰被托住, 它们是正反馈 —— 实测速度估计 1.1m/s
         * 时速度项单独给 +5.9N·m, 车直接飞到 2m/s。
         * phase 0 (摆正) 只做轮子跟随, 让机构不被轮子卡死。 */
        {
            float thb = ctx->state.theta_b;
            float thbd = ctx->state.theta_b_dot;
            float att;
            float v_common = 0.0f;
            int w;
            if (!isfinite(thb)) thb = 0.0f;
            if (!isfinite(thbd)) thbd = 0.0f;
            att = -(STANDUP_ATT_KP * thb + STANDUP_ATT_KD * thbd);
            {
                float vL = raw->wheel_omega[0] * WHEEL_DIR_SIGN_LEFT * MODEL_R_WHEEL;
                float vR = raw->wheel_omega[1] * WHEEL_DIR_SIGN_RIGHT * MODEL_R_WHEEL;
                v_common = 0.5f * (vL + vR);
                if (!isfinite(v_common)) v_common = 0.0f;
            }
            if (r->phase == FSM_RECOVERY_ALIGN)
            {
#if STANDUP_SWING_ONLY
                /* 只测摆正(腿回中位): 轮子完全放开, 不做轮心跟随。
                 * 台架实测跟随环在轮子空载/反馈不匹配时会持续给 ±1N·m,
                 * 轮子会越转越快; 回中测试不需要轮子参与。 */
                for (w = 0; w < CHASSIS_LEG_NUM; w++)
                    out.wheel_torque[w] = 0.0f;
#else
                /* 轮子跟随腿端点运动 (软速度环, ±1N·m):
                 * 腿摆角变化必然要求轮心水平移动; 轮子被卡死时摆矩
                 * 全部压进腿长方向 (折叠位耦合 >10N/N·m), 腿长被泵
                 * 过死点。跟随只消轮子自身阻力, 不去推车体。 */
                for (w = 0; w < CHASSIS_LEG_NUM; w++)
                {
                    const LegState_t *lg = &estimator->joints.leg[w];
                    float ld = isfinite(lg->length_dot) ? lg->length_dot : 0.0f;
                    float th = isfinite(lg->swing) ? lg->swing : 0.0f;
                    float thd = isfinite(lg->swing_dot) ? lg->swing_dot : 0.0f;
                    float l = isfinite(lg->length) ? lg->length : 0.15f;
                    float v_target = -ld * sinf(th) - l * thd * cosf(th);
                    float sign = (w == 0) ? WHEEL_DIR_SIGN_LEFT
                                          : WHEEL_DIR_SIGN_RIGHT;
                    float v_meas =
                        raw->wheel_omega[w] * sign * MODEL_R_WHEEL;
                    float tq = STANDUP_WHEEL_FOLLOW_K * (v_target - v_meas);
                    if (tq > STANDUP_WHEEL_FOLLOW_MAX) tq = STANDUP_WHEEL_FOLLOW_MAX;
                    if (tq < -STANDUP_WHEEL_FOLLOW_MAX) tq = -STANDUP_WHEEL_FOLLOW_MAX;
                    out.wheel_torque[w] = tq;
                }
#endif
            }
            else
            {
                for (w = 0; w < CHASSIS_LEG_NUM; w++)
                {
                    const LegState_t *lg = &estimator->joints.leg[w];
                    float F = leg_ctrl->force[w];
                    float th = isfinite(lg->swing) ? lg->swing : 0.0f;
                    float l = isfinite(lg->length) ? lg->length : 0.15f;
                    float h = l * cosf(th);
                    /* 轮子承重前 (h < 离架高度) 只给跟随级轮矩, 承重后
                     * 才放开姿态环, 否则会把车从台架上滚出去。 */
                    float lim = (h > STANDUP_WHEEL_RELEASE_H)
                                    ? STANDUP_WHEEL_TQ_LIMIT
                                    : STANDUP_WHEEL_TQ_LIMIT_UNLOADED;
                    float tq;
                    if (!isfinite(F)) F = 0.0f;
                    tq = att - MODEL_R_WHEEL * F * sinf(th);
                    if (isfinite(v_common) && fabsf(v_common) > 0.05f)
                        tq -= STANDUP_ROLL_DAMP_K *
                              (v_common - (v_common > 0.0f ? 0.05f : -0.05f));
                    if (!isfinite(tq)) tq = att;
                    if (tq > lim) tq = lim;
                    if (tq < -lim) tq = -lim;
                    out.wheel_torque[w] = tq;
                }
            }
            /* 偏航角速度阻尼: 左右腿粘滑/力不对称会通过差动轮矩
             * 把车转走 (实测 φ 漂到 17°)。符号与 LQR 的 K[0][3]
             * 一致: φ̇>0 -> 左轮 +、右轮 -, 抑制继续偏转。 */
            {
                float yaw_t = STANDUP_YAW_KD * ctx->state.phi_dot;
                if (yaw_t > STANDUP_YAW_MAX) yaw_t = STANDUP_YAW_MAX;
                if (yaw_t < -STANDUP_YAW_MAX) yaw_t = -STANDUP_YAW_MAX;
                out.wheel_torque[0] += yaw_t;
                out.wheel_torque[1] -= yaw_t;
                if (out.wheel_torque[0] > STANDUP_WHEEL_TQ_LIMIT)
                    out.wheel_torque[0] = STANDUP_WHEEL_TQ_LIMIT;
                if (out.wheel_torque[0] < -STANDUP_WHEEL_TQ_LIMIT)
                    out.wheel_torque[0] = -STANDUP_WHEEL_TQ_LIMIT;
                if (out.wheel_torque[1] > STANDUP_WHEEL_TQ_LIMIT)
                    out.wheel_torque[1] = STANDUP_WHEEL_TQ_LIMIT;
                if (out.wheel_torque[1] < -STANDUP_WHEEL_TQ_LIMIT)
                    out.wheel_torque[1] = -STANDUP_WHEEL_TQ_LIMIT;
            }
            /* 起身阶段不走 LQR 轮通道: 清积分, 交接后从干净状态开始 */
            balance->i_sd = 0.0f;
            balance->i_thb = 0.0f;
            balance->int_on = 0U;
            balance->int_hold = 0U;
        }
        if (CHASSIS_LQR_ENABLE && r->active && r->phase == FSM_RECOVERY_RAISE &&
            StandupHandover_Ready(&(*r->io.handover), &(*r->io.observation)))
        {
            float startup_input[4] = {out.wheel_torque[0], out.wheel_torque[1],
                                       out.leg_torque[0], out.leg_torque[1]};
            StandupHandover_Start(&(*r->io.handover), &(*r->io.observation),
                                   startup_input);
            r->active = 0U;
            r->phase = FSM_RECOVERY_DONE;
            r->stable_cnt = 0U;
            r->break_scale = 0.0f;
            leg_ctrl->breakaway = 0.0f;
            /* 保留每条腿的实测参考，不把左右腿强制跳到平均值。 */
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                ctx->ref.leg_len[i] = leg_len[i];
        }
    }

    ctx->input = out;
    r->output_valid = 1U;
    if (r->phase == FSM_RECOVERY_DONE)
    {
        r->completed = 1U;
        return 1;
    }
    return 0;
}
