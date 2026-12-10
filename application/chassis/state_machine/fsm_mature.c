/**
 * @file fsm_mature.c
 * @brief Mature (稳态平衡) 子状态机: LQR 平衡步 (2026-12-10 从 chassis.c 移入)
 *
 * 每拍顺序: 位置/姿态参考 -> 交接高度 -> 腿长支撑 -> LQR/交接 blend/约束。
 * 硬件访问通过 FsmMatureIo (chassis.c 初始化时绑定), LQR 输出写入
 * io.virtual_input, OutputMap 仍由 chassis.c 执行。
 */
#include "fsm_mature.h"
#include "model_generated.h"
#include "leg_kinematics.h"
#include <math.h>
#include <string.h>

void FsmMature_Bind(FsmMature_t *m, const FsmMatureIo *io)
{
    if (m == 0 || io == 0)
        return;
    m->io = *io;
}

void FsmMature_Enter(FsmMature_t *m, ChassisCtx_t *ctx)
{
    if (m == 0)
        return;
    m->phase = FSM_MATURE_INIT;
    m->time = 0.0f;
    m->output_valid = 0U;
    m->speed_shaped = 0.0f;
    m->speed_acceleration = 0.0f;
    m->theta_ffd = 0.0f;
    m->theta_ffd_dot = 0.0f;
    m->yaw_rate_prev = 0.0f;
    m->swing_derate = 1.0f;
    m->shaped_init = 0U;
    SwingFeedforward_Reset(&m->swing_ff);
    AntiFlip_Init(&m->anti_flip);
    if (ctx != 0)
        ctx->ref.gain_mask = 0x3FFU;
}

/* 起身/重新 arm: 参考锁存与积分从头开始 */
void FsmMature_Reset(FsmMature_t *m)
{
    int i;
    if (m == 0)
        return;
    m->s_ref = 0.0f;
    m->s_ref_valid = 0U;
    m->swing_slew_init = 0U;
    m->pitch_slew_init = 0U;
    m->theta_trim = 0.0f;
    m->handover_started_prev = 0U;
    m->handover_soft_cnt = 0U;
    m->roll_integral = 0.0f;
    m->land_tick = 0U;
    m->speed_shaped = 0.0f;
    m->speed_acceleration = 0.0f;
    m->theta_ffd = 0.0f;
    m->theta_ffd_dot = 0.0f;
    m->yaw_rate_prev = 0.0f;
    m->swing_derate = 1.0f;
    m->shaped_init = 0U;
    SwingFeedforward_Reset(&m->swing_ff);
    AntiFlip_Init(&m->anti_flip);
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        m->swing_slew[i] = 0.0f;
}

/* 13.12/15.5 指令整形 + 13.13 防翻 + 15.4 大摆角降权 + 15.2 摆腿前馈 */
static void mature_tracking_update(FsmMature_t *m, float dt)
{
    ChassisCtx_t *ctx = m->io.ctx;
    const ChassisEstimator_t *est = m->io.estimator;
    float h = 0.0f, sw_avg = 0.0f;
    int i;

    if (ctx == 0 || est == 0)
        return;
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
    {
        float l = est->joints.leg[i].length;
        float th = est->joints.leg[i].swing;
        if (!isfinite(l)) l = 0.2f;
        if (!isfinite(th)) th = 0.0f;
        /* 竖直高度与起身阶段的 h_ref 同一定义: h = l*cosθ */
        h += l * cosf(th);
        sw_avg += fabsf(th);
    }
    h *= 0.5f;
    sw_avg *= 0.5f;

#if CHASSIS_MATURE_ADVANCED_ENABLE
    /* 13.12/15.5: 按高度调度限加速度/限速度, 与 h_ref 同一高度定义 */
    {
        if (!m->shaped_init)
        {
            m->speed_shaped = 0.0f;
            m->speed_acceleration = 0.0f;
            m->shaped_init = 1U;
        }
        SwingFeedforward_ShapeSpeed(ctx->command.speed, ctx->state.s_dot, h, dt,
                                     &m->speed_shaped, &m->speed_acceleration);
        ctx->ref.speed_ref = m->speed_shaped;
    }

    /* 13.13 防翻: 侧翻临界 + 偏航加速度预算 + LTR + 大摆角降额 */
    {
        AntiFlipInput in;
        float yaw_acc = (ctx->ref.yaw_rate_ref - m->yaw_rate_prev) / dt;
        if (yaw_acc > 50.0f) yaw_acc = 50.0f;
        if (yaw_acc < -50.0f) yaw_acc = -50.0f;
        m->yaw_rate_prev = ctx->ref.yaw_rate_ref;
        in.speed = ctx->state.s_dot;
        in.yaw_rate_cmd = ctx->ref.yaw_rate_ref;
        in.yaw_accel_cmd = yaw_acc;
        in.h = h;
        in.swing_abs_avg = sw_avg;
        in.support[0] = est->support.force[0];
        in.support[1] = est->support.force[1];
        in.support_valid = est->support.valid;
        in.on_ground[0] = ctx->detect.on_ground[0];
        in.on_ground[1] = ctx->detect.on_ground[1];
        in.gyro_mode = (ctx->work_mode == CHASSIS_WORK_GYRO) ? 1U : 0U;
        AntiFlip_Apply(&m->anti_flip, &in,
                       &ctx->ref.speed_ref, &ctx->ref.yaw_rate_ref);
    }

    /* 15.4 大摆角参考降权: 30°->45° smoothstep, 下降 10/s、恢复 1.5/s */
    {
        const float start = 30.0f * 0.0174532925f;
        const float stop = 45.0f * 0.0174532925f;
        float target = 1.0f;
        if (sw_avg > start)
        {
            float x = (sw_avg - start) / (stop - start);
            if (x > 1.0f) x = 1.0f;
            target = 1.0f - x * x * (3.0f - 2.0f * x);
        }
        if (target < m->swing_derate)
        {
            m->swing_derate -= 10.0f * dt;
            if (m->swing_derate < target) m->swing_derate = target;
        }
        else
        {
            m->swing_derate += 1.5f * dt;
            if (m->swing_derate > target) m->swing_derate = target;
        }
        ctx->ref.speed_ref *= m->swing_derate;
        ctx->ref.yaw_rate_ref *= m->swing_derate;
    }

    /* 航向轨迹只积分最终允许的角速度，不重复积分 USB/CAN 原始命令。 */
    if (ctx->work_mode != CHASSIS_WORK_FOLLOW)
    {
        ctx->ref.yaw_ref += ctx->ref.yaw_rate_ref * dt;
        while (ctx->ref.yaw_ref > 3.14159265f) ctx->ref.yaw_ref -= 6.28318531f;
        while (ctx->ref.yaw_ref < -3.14159265f) ctx->ref.yaw_ref += 6.28318531f;
    }

    /* 15.2 摆腿前馈 */
    SwingFeedforward_Update(&m->swing_ff, ctx->ref.speed_ref,
                            ctx->state.s_dot, h, dt,
                            &m->theta_ffd, &m->theta_ffd_dot);
#else
    /* 老测法: 不做指令整形/防翻/降权/前馈, 速度参考直通 */
    (void)h;
    (void)sw_avg;
    (void)i;
    m->speed_shaped = ctx->ref.speed_ref;
    m->theta_ffd = 0.0f;
    m->theta_ffd_dot = 0.0f;
#endif
}

static void mature_position_reference(FsmMature_t *m, float dt)
{
    const ChassisEstimator_t *estimator = m->io.estimator;
    ChassisCtx_t *ctx = m->io.ctx;
    StandupHandover *handover = m->io.handover;
    float leg_len[CHASSIS_LEG_NUM];
    int i;

    for (i = 0; i < CHASSIS_LEG_NUM; i++)
        leg_len[i] = estimator->joints.leg[i].length;

    /* 平衡位置: 完整 LQR, 轮子 + 腿矩都走 K 表。
     * 位置参考: 交接过渡期跟随实测 s (位置通道不起作用);
     * 缓交完成瞬间锁存当前位置；加载配平候选按速度指令积分轨迹，
     * 零速时保持轨迹终点。
     * 台架日志 (2026-12-08) 显示交接在 0.6~0.8 m/s 完成,
     * 旧的 0.1 m/s 速度门控全程不满足, 位置通道从未介入,
     * 速度正反馈一路把左腿摆角推到 30°, 触发 swing_recover
     * 清掉腿长力。锁存后前冲距离直接变成位置误差, 由 K[*][0]
     * 主动刹车; 代价是位置保持变硬, 但不再有"运动中位置环永远
     * 不工作"的死区。 */
    if (handover->started &&
        handover->alpha < 1.0f)
    {
        m->s_ref = ctx->state.s;
        m->s_ref_valid = 0U;
    }
    else if (!m->s_ref_valid)
    {
        m->s_ref = ctx->state.s;
        m->s_ref_valid = 1U;
    }
    else if (LQR_IDENT_USE_LOADED_TRIM)
    {
        /* 速度指令积分成轨迹参考，松杆后保持轨迹终点。 */
        if (fabsf(m->s_ref - ctx->state.s) < 1.0f)
            m->s_ref += ctx->ref.speed_ref * dt;
    }
    ctx->ref.position_ref = m->s_ref;
    /* 加载配平候选的 pitch/左右摆角参考与 K 的辨识姿态一致。
     * 旧表使用静态摆角拟合、固定偏置、位置慢积分和速度摆角修正。
     * 姿态参考从入口实测值限速趋近各自目标。 */
    {
        float trim_pitch = 0.0f, trim_swing = 0.0f;
        float trim_swing_leg[2];
        LQRTrim_Get(leg_len[0], leg_len[1], &trim_pitch, &trim_swing);
        LQRTrimLegs_Get(leg_len[0], leg_len[1], trim_swing_leg);
        (void)trim_swing;
        if (!isfinite(trim_pitch)) trim_pitch = 0.0f;
        /* 接管时从实测俯仰开始，按 0.7 rad/s 趋近目标。 */
        if (!m->pitch_slew_init)
        {
            float pb = ctx->state.theta_b;
            if (!isfinite(pb)) pb = 0.0f;
            if (pb > 0.5f) pb = 0.5f;
            if (pb < -0.5f) pb = -0.5f;
            m->pitch_slew = pb;
            m->pitch_slew_init = 1U;
        }
        {
            /* 3.0 rad/s 会把 9° 交接俯仰在 50ms 内拉平, 俯仰误差
             * 涨太快; 放慢到 0.7 rad/s (~0.22s), 配合软接管。 */
            float pitch_target = trim_pitch;
            if (!LQR_IDENT_USE_LOADED_TRIM)
                pitch_target += LQR_STATIC_PITCH_BIAS;
            float pstep = 0.7f * dt;
            float pd = pitch_target - m->pitch_slew;
            if (pd > pstep) m->pitch_slew += pstep;
            else if (pd < -pstep) m->pitch_slew -= pstep;
            else m->pitch_slew = pitch_target;
        }
        ctx->ref.pitch = m->pitch_slew;
        ctx->ref.pitch_dot = 0.0f;
        if (!m->swing_slew_init)
        {
            m->theta_trim = 0.0f;
            /* 交接瞬间参考取实测摆角，随后限速趋近目标，
             * 避免参考切换形成摆角误差阶跃。 */
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                float th = estimator->joints.leg[i].swing;
                if (!isfinite(th)) th = 0.0f;
                if (th > 0.50f) th = 0.50f;
                if (th < -0.50f) th = -0.50f;
                m->swing_slew[i] = th;
                ctx->ref.leg_swing[i] = th;
            }
            m->swing_slew_init = 1U;
        }
        {
            float h0 = estimator->joints.leg[0].length *
                       cosf(estimator->joints.leg[0].swing);
            float h1 = estimator->joints.leg[1].length *
                       cosf(estimator->joints.leg[1].swing);
            float h_avg = 0.5f * (h0 + h1);
            float theta_static;
            float serr;
            uint8_t standing;
            if (!isfinite(h_avg) || h_avg < 0.10f || h_avg > 0.34f)
                h_avg = 0.19f;
            theta_static = -0.0085f - 0.0106f * h_avg;
            serr = ctx->ref.position_ref - ctx->state.s;
            standing = (fabsf(ctx->ref.speed_ref) < 1.0e-3f &&
                        fabsf(ctx->state.s_dot) < 0.30f &&
                        fabsf(ctx->state.theta_b_dot) < 0.50f) ? 1U : 0U;
            if (!LQR_IDENT_USE_LOADED_TRIM && standing && isfinite(serr))
            {
                /* 慢积分: 位置误差 -> 摆角偏置. 只在零速/慢速时积分,
                 * 误差钳 ±0.1 m, 输出限幅 ±5°, 防止长时间饱和
                 * (旧版 0.07 增益不钳误差 + 未限幅时出现过约 10s 后
                 * 突然加速, 这里两级都收住了). */
                float etrim = serr;
                if (etrim > 0.10f) etrim = 0.10f;
                if (etrim < -0.10f) etrim = -0.10f;
                m->theta_trim += LQR_TRIM_KI * etrim * dt;
                if (m->theta_trim > 0.0873f) m->theta_trim = 0.0873f;
                if (m->theta_trim < -0.0873f) m->theta_trim = -0.0873f;
            }
            if (!isfinite(m->theta_trim))
                m->theta_trim = 0.0f;
            /* 参考限速 0.15 rad/s (~8.6°/s) 爬向目标, 避免阶跃 */
            {
                float step = 0.15f * dt;
                /* 旧表速度修正使摆角参考随速度误差变化，
                 * 此修正直接叠加在静态参考限速之后。 */
                float lean = LQR_SPEED_LEAN_GAIN *
                    (ctx->state.s_dot - ctx->ref.speed_ref);
                /* 加载配平候选由完整 K 协调轮腿，参考使用同一配平点。 */
                if (LQR_IDENT_USE_LOADED_TRIM)
                    lean = 0.0f;
                if (lean > LQR_SPEED_LEAN_MAX) lean = LQR_SPEED_LEAN_MAX;
                if (lean < -LQR_SPEED_LEAN_MAX) lean = -LQR_SPEED_LEAN_MAX;
                if (!isfinite(lean)) lean = 0.0f;
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    float previous_ref = ctx->ref.leg_swing[i];
                    float target = theta_static +
                        LQR_STATIC_SWING_BIAS + m->theta_trim;
                    if (LQR_IDENT_USE_LOADED_TRIM)
                        target = trim_swing_leg[i];
                    /* 15.2/15.3: 前馈摆角与静态配平合成 */
                    target += m->theta_ffd;
                    if (target > 0.45f) target = 0.45f;
                    if (target < -0.45f) target = -0.45f;
                    float d = target - m->swing_slew[i];
                    if (d > step)
                        m->swing_slew[i] += step;
                    else if (d < -step)
                        m->swing_slew[i] -= step;
                    else
                        m->swing_slew[i] = target;
                    ctx->ref.leg_swing[i] = m->swing_slew[i] - lean;
                    /* 对最终参考求导，包含配平、前馈、钳位和限速。 */
                    ctx->ref.leg_swing_dot[i] =
                        (ctx->ref.leg_swing[i] - previous_ref) / dt;
                }
            }
        }
    }
    /* 参考生成结束 */
}

static void mature_handover_height(FsmMature_t *m, float dt)
{
    ChassisCtx_t *ctx = m->io.ctx;
    StandupHandover *handover = m->io.handover;
    const StandupHandoverObservation *observation = m->io.observation;
    int i;

    StandupHandover_Update(handover, observation, dt);
    if (handover->started)
    {
        const float max_step = LEG_RAISE_RATE * dt;
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            float target = handover->height_ref[i] /
                fmaxf(cosf(observation->swing[i]), 0.5f);
            /* 高度与腿长不是同一量，大摆角时仍不得越过腿长工作区。 */
            target = fmaxf(LEG_KIN_LEN_MIN, fminf(LEG_KIN_LEN_MAX, target));
            float delta = target - ctx->ref.leg_len[i];
            delta = fmaxf(-max_step, fminf(max_step, delta));
            ctx->ref.leg_len[i] += delta;
        }
        /* 缓交阶段 (alpha<1) 与完整 LQR 的高度参考相同, 无需切换 */
    }
}

static void mature_leg_support(FsmMature_t *m, uint32_t tick)
{
    const SensorRaw_t *raw = m->io.raw;
    const ChassisEstimator_t *estimator = m->io.estimator;
    ChassisCtx_t *ctx = m->io.ctx;
    LegLengthCtrl_t *leg_ctrl = m->io.leg_ctrl;
    StandupHandover *handover = m->io.handover;
    int i;

    /* 使用与 K 相同配平点的轴向力，避免长腿静态误差把工作点推出表。
     * 旧表返回 0，腿长环保留原质量模型前馈。 */
    LQRSupport_Get(estimator->joints.leg[0].length,
                   estimator->joints.leg[1].length, leg_ctrl->support_trim);

    /* LQR 阶段的腿长支撑: LQR 的 4 个输入只有轮矩和摆矩, 车重必须
     * 由腿长环的轴向力托住。之前这里不调用 LegLengthCtrl, force 停留
     * 在交接瞬间的旧值，会使交接后支撑跟踪失效。参考从各腿实测值
     * 限速升高，前馈与腿长闭环共同提供支撑。DM 断电日志不作故障依据。 */
    {
        /* 保留当前起身基线的过冲衰减：超过参考 0~30 mm 时，前馈
         * 线性降到零，取左右较小缩放。全腿长调 K 未放宽此保护。 */
        float ff = STANDUP_GRAVITY_FF_SCALE;
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            float over = estimator->joints.leg[i].length -
                         ctx->ref.leg_len[i];
            if (over > 0.0f)
            {
                float sc = 1.0f - over / 0.030f;
                if (sc < 0.0f) sc = 0.0f;
                if (sc < ff) ff = sc;
            }
        }
        leg_ctrl->gravity_scale = ff;
    }
    leg_ctrl->vel_ref = 0.0f;
    /* LQR 阶段腿长环恢复权限 (此前三项全 0, 腿一被腿矩压下去
     * 就出不来折叠段, 实测 K 表腿矩 +3.6 N·m 时腿长掉到 128mm):
     * - extend_assist: 误差 >3mm 时软加最多 22N, 到 3mm 内自动消失;
     * - breakaway: 低于折叠门限且未到目标时帮助伸出；合法短腿目标
     *   不应持续触发 90 N 的“脱困力”。 */
    leg_ctrl->extend_assist = 1.0f;
    {
        float l0 = estimator->joints.leg[0].length;
        float l1 = estimator->joints.leg[1].length;
        float lmin = fminf(l0, l1);
        float threshold = fminf(0.148f,
            fminf(ctx->ref.leg_len[0], ctx->ref.leg_len[1]) - 0.003f);
        float brk = 0.0f;
        if (isfinite(lmin) && lmin < threshold)
        {
            brk = 90.0f * (threshold - lmin) / 0.020f;
            if (brk > 90.0f) brk = 90.0f;
            if (brk < 0.0f) brk = 0.0f;
        }
        leg_ctrl->breakaway = brk;
    }
    if ((tick % 2U) == 0U)
    {
        /* MATURE 滚转环: 输出左右腿长差, 叠加到限速后的腿长参考。
         * tan γ = (hl-hr)/W, 正 γ(左高) -> ∆hroll<0 -> 左短右长。 */
        float roll_off[CHASSIS_LEG_NUM] = {0.0f, 0.0f};
        {
            float g = raw->imu.roll;
            float gd = raw->imu.gyro[0];
            float tg = tanf(g);
            if (isfinite(tg) && isfinite(gd))
            {
                m->roll_integral += MATURE_ROLL_KI * (0.0f - tg) * 0.002f;
                if (m->roll_integral > MATURE_ROLL_MAX)
                    m->roll_integral = MATURE_ROLL_MAX;
                if (m->roll_integral < -MATURE_ROLL_MAX)
                    m->roll_integral = -MATURE_ROLL_MAX;
                {
                    float dh = MATURE_ROLL_KP * (0.0f - tg) +
                               MATURE_ROLL_KD * (0.0f - gd) +
                               m->roll_integral;
                    if (dh > MATURE_ROLL_MAX) dh = MATURE_ROLL_MAX;
                    if (dh < -MATURE_ROLL_MAX) dh = -MATURE_ROLL_MAX;
                    roll_off[LEG_SIDE_LEFT] = dh;   /* 左腿 +∆hroll */
                    roll_off[LEG_SIDE_RIGHT] = -dh; /* 右腿 -∆hroll */
                }
            }
        }
        /* 承重平衡: 恢复车体质量对应的阻尼 */
        leg_ctrl->damp = handover->started ?
            40.0f + 80.0f * handover->alpha : 120.0f;
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
            LegLengthCtrl_Update(leg_ctrl, i,
                                 &estimator->joints.leg[i],
                                 ctx->ref.leg_len[i] + roll_off[i],
                                 0.002f);
    }
}

static void mature_balance_output(FsmMature_t *m, float dt)
{
    ChassisCtx_t *ctx = m->io.ctx;
    const ChassisEstimator_t *estimator = m->io.estimator;
    const SensorRaw_t *raw = m->io.raw;
    BalanceControl_t *balance = m->io.balance;
    ChassisVirtualInput_t *virtual_input = m->io.virtual_input;
    StandupHandover *handover = m->io.handover;
    float leg_len[CHASSIS_LEG_NUM];
    int i;
    (void)dt;

    for (i = 0; i < CHASSIS_LEG_NUM; i++)
        leg_len[i] = estimator->joints.leg[i].length;

    /* 正式 LQR 平衡: 全通道，使用调度增益表。
     * 轮子行摆角列的运行时缩放已去掉 —— 它把腿摆模态推到了
     * 右半平面 (见 BalanceControl_Update 顶部说明)。 */
    /* LQR 阶段速度保护 (与起身阶段同阈值): 车体速度 >0.7 或
     * 轮速 >1.2 立即全车失能, 防止再出现跑到 3m/s 翻车。 */
    {
        float vb = ctx->state.s_dot;
        float vl = raw->wheel_omega[0] *
                   WHEEL_DIR_SIGN_LEFT * MODEL_R_WHEEL;
        float vr = raw->wheel_omega[1] *
                   WHEEL_DIR_SIGN_RIGHT * MODEL_R_WHEEL;
        float vg = 0.5f * (vl + vr);
        *m->io.dbg_v_body = vb;
        *m->io.dbg_v_ground = vg;
#if STANDUP_SPEED_GUARD
        if ((isfinite(vb) && fabsf(vb) > STANDUP_SPEED_STOP) ||
            (isfinite(vg) && fabsf(vg) > STANDUP_SPEED_WHEEL_STOP))
            *m->io.hard_stop = 1U;
#endif
    }
    /* 交接速度误差限幅: 缓交期间 (±0.12) 防止接管瞬间速度项阶跃;
     * 缓交完成后最多再保持到 m->handover_soft_cnt=500 (0.5 s), 然后
     * 放开到 1.0。
     * 2026-12-09: 不能用 "|s_dot|<0.1 才放开" (老代码). 车带着
     * ~0.5 m/s 进来时速度项被钳在 ±1.3 N·m, 俯仰项更大, 车停不
     * 下来 -> still_time 永远为 0 -> 速度环永久弱权限 -> 一路往
     * 前冲. 改成按时间放开, 车才有刹车权限。 */
    balance->speed_err_limit =
        (handover->started &&
         (handover->alpha < 1.0f ||
          m->handover_soft_cnt < 500U)) ? 0.12f : 1.0f;
    /* 缓交完成且双轮承重后才允许稳态积分；失去承重立即清零。 */
    BalanceControl_SetIntegralEnabled(balance,
        (!handover->started || handover->alpha >= 1.0f) &&
        ctx->detect.on_ground[0] && ctx->detect.on_ground[1]);
    if (BalanceControl_Update(balance, &ctx->state,
                              &ctx->ref, leg_len,
                              virtual_input) == 0)
    {
        if (handover->started)
        {
            float input[4];
            /* 交接使用原始反馈，避免先限幅再叠加差值丢掉恢复权限。 */
            for (i = 0; i < 4; ++i)
                input[i] = balance->u[i];
            StandupHandover_Blend(handover, input);
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                virtual_input->wheel_torque[i] = input[i];
                virtual_input->leg_torque[i] = input[i + 2];
            }
        }
#if CHASSIS_MATURE_ADVANCED_ENABLE
        /* 防劈叉环 (13.14): 左右摆角差 -> 差动摆矩 */
        {
            float dth = ctx->state.theta_l[0] - ctx->state.theta_l[1];
            float dthd = ctx->state.theta_l_dot[0] - ctx->state.theta_l_dot[1];
            float dtau = MATURE_SPLIT_KP * dth + MATURE_SPLIT_KD * dthd;
            if (dtau > MATURE_SPLIT_MAX) dtau = MATURE_SPLIT_MAX;
            if (dtau < -MATURE_SPLIT_MAX) dtau = -MATURE_SPLIT_MAX;
            dtau *= StandupHandover_FeedbackAuthority(handover);
            virtual_input->leg_torque[0] -= dtau;
            virtual_input->leg_torque[1] += dtau;
        }
#endif
        /* 交接输出约束: 初始差值由 StandupHandover 消退；
         * 当前 LQR 反馈直接参与输出，随后执行摆角约束。 */
        {
            float input[4] = {virtual_input->wheel_torque[0], virtual_input->wheel_torque[1],
                              virtual_input->leg_torque[0], virtual_input->leg_torque[1]};
            StandupHandover_Clamp(handover, input);
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                virtual_input->wheel_torque[i] = input[i];
                virtual_input->leg_torque[i] = input[i + 2];
            }
        }
        /* 摆角硬约束: 25°~40° 软限，40° 与 swing_recover 同阈值。
         * 最终虚拟腿矩向外时衰减；超过 40° 清除向外分量。
         * 约束直接作用于差值消退与限幅后的最终虚拟腿矩。 */
        {
            const float sw_soft = 0.436332f; /* 25° */
            const float sw_lim = 0.6981317f; /* 40° */
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                float sw = estimator->joints.leg[i].swing;
                float u2 = virtual_input->leg_torque[i];
                float a = fabsf(sw);
                float s = 1.0f;
                if (a > sw_soft)
                {
                    s = (sw_lim - a) / (sw_lim - sw_soft);
                    if (s < 0.0f) s = 0.0f;
                }
                if ((sw > 0.0f && u2 > 0.0f) ||
                    (sw < 0.0f && u2 < 0.0f))
                    virtual_input->leg_torque[i] = u2 * s;
            }
        }
        if (handover->started && m->handover_soft_cnt < 1600U)
            m->handover_soft_cnt++;
        /* 2026-12-09: 去掉刹车-俯仰协调限幅 (老代码没有这一层).
         * 它在 |theta_b|>0.03 后把低头方向的轮矩压到 0.5 N·m,
         * 而刹车本身就让车低头——越刹越低头、刹车权限越小,
         * 车减不了速并出现"走一下停一下". 俯仰回稳交给 LQR
         * 俯仰项, 不再用限幅互相打架. */
        m->output_valid = 1U;
    }
}

void FsmMature_Step(FsmMature_t *m, ChassisCtx_t *ctx,
                    const ChassisDetect_t *detect, float dt)
{
    int i;

    if (m == 0 || ctx == 0)
        return;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    m->time += dt;
    m->output_valid = 0U;

    if (m->phase == FSM_MATURE_INIT)
    {
        /* 参考同步到当前实际值, 避免切换瞬间跳变 */
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            float length = ctx->sensor.leg_len[i];
            /* 最短腿也是有效入口；不得因 100 mm 的数值舍入跳到 250 mm。 */
            if (!isfinite(length) || length < 0.9f * LEG_KIN_LEN_MIN ||
                length > 1.1f * LEG_KIN_LEN_MAX) length = LEG_NOMINAL;
            ctx->ref.leg_len[i] = fmaxf(LEG_KIN_LEN_MIN, fminf(LEG_KIN_LEN_MAX, length));
            ctx->ref.leg_len_dot[i] = 0.0f;
            ctx->ref.leg_swing[i] = ctx->state.theta_l[i];
            ctx->ref.leg_swing_dot[i] = ctx->state.theta_l_dot[i];
        }
        ctx->ref.pitch = ctx->state.theta_b;
        ctx->ref.pitch_dot = ctx->state.theta_b_dot;
        ctx->ref.speed_ref = 0.0f;
        /* 按来路对账 (文档 13.7 Init) */
        switch (ctx->last_mode)
        {
        case CHASSIS_MODE_RECOVERY:
            /* 从 Recovery 来: 位置/速度/航向参考清零 */
            ctx->ref.position_ref = ctx->state.s;
            ctx->ref.speed_ref = 0.0f;
            ctx->ref.yaw_ref = ctx->state.phi;
            ctx->ref.yaw_rate_ref = 0.0f;
            break;
        case CHASSIS_MODE_FLIGHT:
        case CHASSIS_MODE_JUMP:
            /* 从 Flight/Jump 来: 保留 Return 写入的 Δs 位置参考,
             * 落地缓冲 300 ms, 首拍只跟速度 (文档 13.7 Init) */
            m->land_tick = 300U;
            break;
        case CHASSIS_MODE_STEP:
            /* 从台阶来: 保留 Return 写入的位置/速度参考 */
            break;
        default:
            ctx->ref.position_ref = ctx->state.s;
            ctx->ref.speed_ref = 0.0f;
            ctx->ref.yaw_ref = ctx->state.phi;
            ctx->ref.yaw_rate_ref = 0.0f;
            break;
        }
        m->phase = FSM_MATURE_CTRL;
        m->time = 0.0f;
    }

    /* 增益掩码调度 (文档 13.15): WARN 掩码优先, 落地缓冲屏蔽位置通道 */
    {
        uint16_t mask = 0x3FFU;
        if (detect != 0 && detect->fault == FAULT_WARN)
            mask = 0x3F2U;
        if (m->land_tick > 0U)
        {
            m->land_tick--;
            mask &= (uint16_t)~0x001U; /* m_land: 只跟速度不跟位置 */
        }
        ctx->ref.gain_mask = mask;
    }

    if (!m->io.armed || m->io.raw == 0 || m->io.estimator == 0 ||
        m->io.leg_ctrl == 0 || m->io.balance == 0 ||
        m->io.virtual_input == 0 || m->io.handover == 0 ||
        m->io.observation == 0 || m->io.hard_stop == 0)
        return;

    /* 只在交接完成 (或调试路径标记完成) 后接管 */
    if (!m->io.handover->started &&
        !(m->io.recovery_completed != 0 && *m->io.recovery_completed))
        return;

    /* 交接启动沿: 速度误差门控从零开始 (原 chassis.c 的 last_started) */
    if (m->io.handover->started && !m->handover_started_prev)
        m->handover_soft_cnt = 0U;
    m->handover_started_prev = m->io.handover->started;

    mature_tracking_update(m, dt);
    mature_position_reference(m, dt);
    mature_handover_height(m, dt);
    mature_leg_support(m, m->io.tick);
    mature_balance_output(m, dt);
}
