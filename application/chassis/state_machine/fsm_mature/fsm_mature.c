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
#include "cross_bank.h"
#include <math.h>
#include <string.h>

/* 小陀螺横向载荷居中慢配平: 用很小的差动腿长把左右支持力拉向中线.
 * 配平项上限 18mm/腿; 总差动仍按 roll_max 限幅. */
#define MATURE_LOAD_CENTER_KP_S     0.060f /* m/s per LTR */
#define MATURE_LOAD_CENTER_DEADBAND 0.02f  /* LTR 死区 */
#define MATURE_LOAD_CENTER_MAX_M    0.018f /* 配平项上限 18mm/腿 */
/* 左右腿伸缩同步: 允许 roll/load 参考差, 只纠正实际腿长相对各自参考的
 * 左右跟踪差; 差模力限幅, 避免和滚转/载荷环打架造成振荡. */
#define MATURE_LEG_SYNC_KP          500.0f /* N/m */
#define MATURE_LEG_SYNC_KD          40.0f  /* N/(m/s) */
#define MATURE_LEG_SYNC_DEADBAND_M  0.0010f
#define MATURE_LEG_SYNC_MAX_N       15.0f

#ifndef GROUND_HANDOVER_SPEED_ERROR_MAX
#define GROUND_HANDOVER_SPEED_ERROR_MAX 0.8f
#endif

#ifndef MATURE_PITCH_REF_RATE
#define MATURE_PITCH_REF_RATE 3.0f
#ifndef MATURE_HANDOVER_PITCH_REF_RATE
#define MATURE_HANDOVER_PITCH_REF_RATE 1.5f /* 交接首段缓起: 20°姿态直接3rad/s会顶满轮/腿矩 */
#endif
#endif
#ifndef MATURE_SWING_REF_RATE
#define MATURE_SWING_REF_RATE 1.0f  /* 交接时实测摆角可到 20°, 5rad/s 会在 0.07s 内把腿甩到反向 */
#endif

/* 打滑时轮矩速度/位置跟踪项的最小比例: trust=1 -> 1.0, trust=0 -> 下限。
 * 保留足够驱动权限避免低速跟踪完全消失, 但把空转趋势压下来;
 * 姿态项 (俯仰/摆角) 不参与缩放。恢复时按斜率缓放, 避免抓地瞬间突跳。 */
#ifndef LQR_SLIP_TRACK_MIN_SCALE
#define LQR_SLIP_TRACK_MIN_SCALE 0.40f
#endif
#ifndef LQR_SLIP_TRACK_RELEASE_RATE
#define LQR_SLIP_TRACK_RELEASE_RATE 1.0f /* 1/s, 1.0 -> 0.6s 从下限恢复到满权限 */
#endif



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
    /* Every return path starts fresh; only io bindings survive. */
    FsmMature_Reset(m);
    m->phase = FSM_MATURE_INIT;
    m->time = 0.0f;
    m->output_valid = 0U;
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
    m->roll_off = 0.0f;
    m->load_center_trim = 0.0f;
    m->land_tick = 0U;
    m->is_landing = 0U;
    m->speed_shaped = 0.0f;
    m->speed_acceleration = 0.0f;
    m->theta_ffd = 0.0f;
    m->theta_ffd_dot = 0.0f;
    m->yaw_rate_prev = 0.0f;
    m->swing_derate = 1.0f;
    m->shaped_init = 0U;
    m->slip_track_gain = 1.0f;
    m->s_dot_prev = 0.0f;
    m->s_dot_accel_f = 0.0f;
    m->runaway_time = 0.0f;
    if (m->io.balance != 0)
        m->io.balance->track_scale = 1.0f;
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
        if (ctx->work_mode == CHASSIS_WORK_GYRO)
        {
            /* 小陀螺是纯原地自转: 加减速整形/急加速检测不参与平移,
             * 直接锁定速度参考为 0, 避免自转时的估计残差被当成急加速
             * 或减速而干扰自转。 */
            m->speed_shaped = 0.0f;
            m->speed_acceleration = 0.0f;
            m->runaway_time = 0.0f;
        }
        else
        {
            SwingFeedforward_ShapeSpeed(ctx->command.speed, ctx->state.s_dot, h, dt,
                                         &m->speed_shaped, &m->speed_acceleration);
        }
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

    /* 15.2 摆腿前馈: 小陀螺不注入平移摆动前馈 */
    if (ctx->work_mode == CHASSIS_WORK_GYRO)
    {
        SwingFeedforward_Reset(&m->swing_ff);
        m->theta_ffd = 0.0f;
        m->theta_ffd_dot = 0.0f;
    }
    else
    {
        SwingFeedforward_Update(&m->swing_ff, ctx->ref.speed_ref,
                                ctx->state.s_dot, h, dt,
                                &m->theta_ffd, &m->theta_ffd_dot);
    }
#else
    /* 不启用高级整形时也必须更新参考，不能停留在上一模式的值。 */
    (void)h;
    (void)sw_avg;
    (void)i;
    (void)dt;
    ctx->ref.speed_ref = ctx->command.speed;
    m->speed_shaped = ctx->ref.speed_ref;
    m->theta_ffd = 0.0f;
    m->theta_ffd_dot = 0.0f;
    /* 非 advanced 路径也必须积分航向参考，否则 LQR 的 yaw 位置项会一直
     * 和 yaw_rate_ref 打架，转向只能转出一个很小的稳态偏角。 */
    if (ctx->work_mode != CHASSIS_WORK_FOLLOW)
    {
        ctx->ref.yaw_ref += ctx->ref.yaw_rate_ref * dt;
        while (ctx->ref.yaw_ref > 3.14159265f) ctx->ref.yaw_ref -= 6.28318531f;
        while (ctx->ref.yaw_ref < -3.14159265f) ctx->ref.yaw_ref += 6.28318531f;
    }
#endif
}

static void mature_position_reference(FsmMature_t *m, float dt)
{
    const ChassisEstimator_t *estimator = m->io.estimator;
    ChassisCtx_t *ctx = m->io.ctx;
    float leg_len[CHASSIS_LEG_NUM];
    int i;

    for (i = 0; i < CHASSIS_LEG_NUM; i++)
        leg_len[i] = estimator->joints.leg[i].length;

    /* Init 已按来路设置新原点及 Return 的位置差。
     * 交接 alpha 不再覆盖它；被挡住且误差 >=1 m 时停止积分。 */
    if (ctx->work_mode == CHASSIS_WORK_GYRO)
    {
        /* 小陀螺是纯原地自转: 进入/保持 GYRO 时位置参考跟随当前位置，
         * 不追切模式前遗留的 s_ref 位置误差。否则位置环会在自转同时
         * 输出共模轮矩做平移，瞬时转动中心偏到一侧轮子附近，表现为
         * “绕一个轮子偏心转”。速度参考仍为 0，由速度项抑制真实平移。 */
        m->s_ref = ctx->state.s;
        m->s_ref_valid = 1U;
    }
    else if (!m->s_ref_valid)
    {
        m->s_ref = ctx->state.s;
        m->s_ref_valid = 1U;
    }
    else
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
        /* 从入口实测姿态斜坡到本车 K 表对应的配平点。 */
        if (!m->pitch_slew_init)
        {
            float pb = ctx->state.theta_b;
            if (!isfinite(pb)) pb = 0.0f;
            m->pitch_slew = pb;
            m->pitch_slew_init = 1U;
        }
        {
            float pitch_target = trim_pitch;
            {
                uint8_t handover_done =
                    (m->io.handover == 0 || !m->io.handover->started ||
                     m->io.handover->alpha >= 1.0f) ? 1U : 0U;
                uint8_t quasi_static =
                    (fabsf(ctx->ref.speed_ref) < 0.05f &&
                     fabsf(ctx->command.speed) < 0.05f &&
                     fabsf(ctx->state.s_dot) < 0.25f &&
                     fabsf(ctx->state.theta_b_dot) < 0.50f) ? 1U : 0U;
                if (handover_done && quasi_static &&
                    estimator->com.valid && estimator->com.confidence > 0.20f &&
                    isfinite(estimator->com.pitch_trim))
                {
                    float ct = estimator->com.pitch_trim;
                    if (ct > 0.030f) ct = 0.030f;
                    if (ct < -0.030f) ct = -0.030f;
                    pitch_target += ct;
                }
            }
            if (!LQR_IDENT_USE_LOADED_TRIM)
                pitch_target += LQR_STATIC_PITCH_BIAS;
            if (ctx->detect.cross_bank[0] || ctx->detect.cross_bank[1])
                pitch_target += CROSS_BANK_PITCH_BIAS_RAD;
            float pitch_rate = MATURE_PITCH_REF_RATE;
            if (m->io.handover && m->io.handover->started &&
                m->io.handover->alpha < 1.0f)
                pitch_rate = MATURE_HANDOVER_PITCH_REF_RATE;
            float pstep = pitch_rate * dt;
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
            /* 两腿共用同一起始摆角 (取均值), 否则各自的参考会从不同起点
             * 出发, 再被 LQR 的强摆角增益放大成左右反向摆动. */
            {
                float avg = 0.5f * (estimator->joints.leg[0].swing +
                                    estimator->joints.leg[1].swing);
                if (!isfinite(avg)) avg = 0.0f;
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    m->swing_slew[i] = avg;
                    ctx->ref.leg_swing[i] = avg;
                }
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
            /* 文档 13.7: 无摆腿前馈时以 5 rad/s 回到配平参考。 */
            {
                float step = MATURE_SWING_REF_RATE * dt;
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
                    /* 摆角通道增益大, CoM 的 swing_trim 只保留遥测,
                     * 不作为快参考直接叠加; 重心偏置由慢 pitch 配平 + LESO 吸收. */
                    /* target += estimator->com.swing_trim; */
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
    uint16_t manual_mm = (m->io.leg_target_mm != 0) ? *m->io.leg_target_mm : 0U;
    int i;

    StandupHandover_Update(handover, observation, dt);
    if (manual_mm > 0U)
    {
        /* 遥控 LS 直接给腿长目标 (与高度参考统一为腿长量), 底盘侧用
         * MANUAL_LEG_TRACK_RATE 自行限速, 避免最大/最小腿长切换突跳。 */
        float manual_len = (float)manual_mm * 0.001f;
        const float max_step = MANUAL_LEG_TRACK_RATE * dt;
        manual_len = fmaxf(LEG_KIN_LEN_MIN, fminf(LEG_KIN_LEN_MAX, manual_len));
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            float delta = manual_len - ctx->ref.leg_len[i];
            delta = fmaxf(-max_step, fminf(max_step, delta));
            ctx->ref.leg_len[i] += delta;
            if (handover->started)
            {
                /* 同步交接高度参考, 避免手动目标撤销时参考跳变。 */
                handover->height_ref[i] =
                    ctx->ref.leg_len[i] * cosf(observation->swing[i]);
                handover->height_rate[i] = 0.0f;
            }
        }
    }
    else if (handover->started)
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
    leg_ctrl->mass_scale = 1.0f;
    if (estimator->com.valid && estimator->com.confidence > 0.20f)
        leg_ctrl->mass_scale = estimator->com.mass_scale;

    /* LQR 阶段的腿长支撑: LQR 的 4 个输入只有轮矩和摆矩, 车重必须
     * 由腿长环的轴向力托住。参考从各腿实测值限速升高，前馈与腿长闭环
     * 共同提供支撑。DM 断电日志不作故障依据。
     *
     * MATURE 是承重站立工况，支撑前馈固定为 1，不再按腿长超参考量
     * 削减 gravity_scale：该位置反馈同时改变 PID 刚度(0.25~1x)、
     * 阻尼和前馈力，会和腿长环组成慢外环，实车出现腿长持续振荡并
     * 逐渐带偏 pitch。腿长跟踪交给固定增益 PID+积分/breakaway。 */
    leg_ctrl->gravity_scale = STANDUP_GRAVITY_FF_SCALE;
    leg_ctrl->vel_ref = 0.0f;
    /* LQR 阶段需要抬腿/承重顶升：恢复 extend_assist，但助力爬升已改为
     * 25mm 软斜坡、峰值 60N（原来是 7mm 满助力 32N）。只留 PID 太软，
     * 抬升误差二三十毫米时只有十几牛，顶不动车体。 */
    leg_ctrl->extend_assist = 1.0f;
    {
        float l0 = estimator->joints.leg[0].length;
        float l1 = estimator->joints.leg[1].length;
        float lmin = fminf(l0, l1);
        /* 短腿 LQR 阶段 (2026-12-16): 交接时 ref.leg_len 从当前高度
         * (~133mm) 往目标斜坡下降, 原 threshold=ref-3mm 会在 125~130mm
         * 就触发 20~50N 脱困力; 该力经 OutputMap 的 couple_k 解耦补偿
         * 变成 +10~+25 N·m 正向摆矩, 把 LQR 的 -12 N·m 抵消掉.
         * 脱困力只在真正低于机械卡死线 (~115mm) 时介入, 并仍受目标
         * 腿长限制; 禁止在合法工作腿长段持续顶腿. */
        float threshold = fminf(0.115f,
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
            uint8_t gyro_mode =
                (ctx->work_mode == CHASSIS_WORK_GYRO) ? 1U : 0U;
            if (isfinite(tg) && isfinite(gd))
            {
                if (gyro_mode)
                {
                    /* 小陀螺持续高速自转存在稳态横滚偏置/陀螺耦合，
                     * roll 积分会一路积到限幅，把一条腿持续拉长、另一条
                     * 压短；跟随模式短时转动不会积满。小陀螺下不积分并
                     * 缓慢泄放，只保留比例+阻尼。 */
                    m->roll_integral *= expf(-0.002f / 0.5f);
                }
                else
                {
                    m->roll_integral += MATURE_ROLL_KI * (0.0f - tg) * 0.002f;
                    if (m->roll_integral > MATURE_ROLL_I_MAX)
                        m->roll_integral = MATURE_ROLL_I_MAX;
                    if (m->roll_integral < -MATURE_ROLL_I_MAX)
                        m->roll_integral = -MATURE_ROLL_I_MAX;
                }
                {
                    float roll_max = gyro_mode ? 0.020f : MATURE_ROLL_MAX;
                    float slew = gyro_mode ? 0.08f : 0.15f;
                    float dh = MATURE_ROLL_KP * (0.0f - tg) +
                               MATURE_ROLL_KD * (0.0f - gd) +
                               m->roll_integral;
                    if (dh > roll_max) dh = roll_max;
                    if (dh < -roll_max) dh = -roll_max;
                    {
                        float max_step = slew * 0.002f;
                        float d = dh - m->roll_off;
                        if (d > max_step) d = max_step;
                        if (d < -max_step) d = -max_step;
                        m->roll_off += d;
                    }
                    if (m->roll_off > roll_max) m->roll_off = roll_max;
                    if (m->roll_off < -roll_max) m->roll_off = -roll_max;
                    /* 横向载荷居中慢配平: 小陀螺高转速时用很小的差动腿长
                     * 补偿把左右支持力往中间拉; 限幅 5mm/腿 (总差 10mm), 避免腿长差过大.
                     * ltr<0 (右侧重) -> trim 增 -> 左腿加长/右腿缩短. */
                    if (gyro_mode && estimator->support.valid &&
                        isfinite(estimator->support.force[0]) &&
                        isfinite(estimator->support.force[1]))
                    {
                        float nl = estimator->support.force[0];
                        float nr = estimator->support.force[1];
                        float nt = nl + nr;
                        if (nt > 30.0f)
                        {
                            float ltr = (nl - nr) / nt;
                            if (fabsf(ltr) > MATURE_LOAD_CENTER_DEADBAND)
                            {
                                /* ltr>0 左轮重/质心偏左: 需要左腿加长、右腿缩短
                                 * (正向 total) 把车体向右倾、载荷移向右轮.
                                 * 原实现取负号, 反而把右腿拉长->质心更靠左轮,
                                 * 小陀螺就绕左轮偏心转. */
                                float delta = MATURE_LOAD_CENTER_KP_S * ltr * 0.002f;
                                float next = m->load_center_trim + delta;
                                if (next > MATURE_LOAD_CENTER_MAX_M)
                                    next = MATURE_LOAD_CENTER_MAX_M;
                                if (next < -MATURE_LOAD_CENTER_MAX_M)
                                    next = -MATURE_LOAD_CENTER_MAX_M;
                                m->load_center_trim = next;
                            }
                        }
                    }
                    else
                    {
                        m->load_center_trim *= 0.995f;
                    }
                    {
                        /* 不再用配平项的小限幅覆盖整个横滚差动; 总差动按
                         * roll_max (小陀螺 12mm / 常态 30mm) 限幅. */
                        float total = m->roll_off + m->load_center_trim;
                        if (total > roll_max) total = roll_max;
                        if (total < -roll_max) total = -roll_max;
                        roll_off[LEG_SIDE_LEFT] = total;
                        roll_off[LEG_SIDE_RIGHT] = -total;
                    }
                }
            }
        }
        /* 承重平衡: 恢复车体质量对应的阻尼 */
        leg_ctrl->damp = handover->started ?
            40.0f + 80.0f * handover->alpha : 120.0f;
        float l_ref_sync[CHASSIS_LEG_NUM] = {0.0f, 0.0f};
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            float l_ref_i = ctx->ref.leg_len[i] + roll_off[i];
            if (ctx->detect.cross_bank[i])
                l_ref_i = CROSS_BANK_LEG_REF;
            l_ref_sync[i] = l_ref_i;
            LegLengthCtrl_Update(leg_ctrl, i,
                                 &estimator->joints.leg[i],
                                 l_ref_i, 0.002f);
            if (ctx->detect.cross_bank[i])
            {
                const LegState_t *bank_leg = &estimator->joints.leg[i];
                float bank_err = CROSS_BANK_LEG_REF - bank_leg->length;
                float bank_ld = isfinite(bank_leg->length_dot) ?
                                bank_leg->length_dot : 0.0f;
                float bank_f = 3000.0f * bank_err - 40.0f * bank_ld
                               - (MODEL_M_LEG_L + MODEL_M_WHEEL) * 9.81f;
                if (bank_f > 180.0f) bank_f = 180.0f;
                if (bank_f < -300.0f) bank_f = -300.0f;
                leg_ctrl->force[i] = bank_f;
            }
            /* MATURE 侧超参考净力整形: 实际腿长超过目标 4mm 起，把
             * 向外净力 (电机力+气弹簧力) 在 8mm 内平滑降到 0，保留
             * 负向收腿力；不改通用 LegLengthCtrl，也不清零 PID。
             * 防止小陀螺单腿卸载/一次抬腿过多时被气弹簧直接顶到最长，
             * 避免 ref+12mm 边界反复复位 PID 引起高频振荡。 */
            {
                float over = estimator->joints.leg[i].length - l_ref_i;
                if (over > 0.004f)
                {
                    float net = leg_ctrl->force[i] + leg_ctrl->gas_force[i];
                    if (net > 0.0f)
                    {
                        float sc = 1.0f - (over - 0.004f) / 0.008f;
                        if (sc < 0.0f) sc = 0.0f;
                        if (sc > 1.0f) sc = 1.0f;
                        leg_ctrl->force[i] = net * sc - leg_ctrl->gas_force[i];
                    }
                }
            }
        }
        /* 左右腿实际伸缩同步: 实际腿长与各自参考的差左右不一致时，
         * 给慢的一侧加力、快的一侧减力(差模, 不改变总支撑力)。 */
        {
            const LegState_t *lg0 = &estimator->joints.leg[0];
            const LegState_t *lg1 = &estimator->joints.leg[1];
            float e0 = l_ref_sync[0] - lg0->length;
            float e1 = l_ref_sync[1] - lg1->length;
            float ediff = e1 - e0; /* >0: 右腿落后/需要更多伸展 */
            float vdiff = lg1->length_dot - lg0->length_dot; /* >0: 右腿伸得更快 */
            if (isfinite(ediff) && isfinite(vdiff))
            {
                if (fabsf(ediff) > MATURE_LEG_SYNC_DEADBAND_M)
                {
                    float ex = ediff - copysignf(MATURE_LEG_SYNC_DEADBAND_M, ediff);
                    float sync = MATURE_LEG_SYNC_KP * ex - MATURE_LEG_SYNC_KD * vdiff;
                    if (sync > MATURE_LEG_SYNC_MAX_N) sync = MATURE_LEG_SYNC_MAX_N;
                    if (sync < -MATURE_LEG_SYNC_MAX_N) sync = -MATURE_LEG_SYNC_MAX_N;
                    /* 正力=伸展: sync>0 时右腿加力、左腿减力 */
                    leg_ctrl->force[LEG_SIDE_LEFT] -= sync;
                    leg_ctrl->force[LEG_SIDE_RIGHT] += sync;
                }
            }
        }
#if MATURE_TURN_LOAD_TRANSFER_ENABLE
        /* 论文 13.14 式161: 转向载荷转移前馈。
         * 左转前进 (phi_dot * s_dot > 0) 时左腿推力减、右腿推力增，
         * 抵消离心力把载荷压向外侧轮的力矩；方向随前进/后退自动反号。 */
        {
            float v = ctx->state.s_dot;
            float omega = ctx->state.phi_dot;
            float omega2 = 0.0f;
            float y_com = 0.0f;
            /* 小陀螺原地自转，轮速反相平均后的里程计残差乘 omega
             * 会把假平移当成载荷转移；平移项这里置 0，但纯自转仍可能有
             * 向心加速度：质心横向偏置 y_com 绕转轴旋转需要
             * a_lat = -omega^2 * y_com（左偏为正时向心向右为负），
             * 也要计入左右腿载荷转移，否则会偏载、拉成偏心转。 */
            if (ctx->work_mode == CHASSIS_WORK_GYRO)
                v = 0.0f;
            if (isfinite(omega))
                omega2 = omega * omega;
            if (estimator->com.valid &&
                estimator->com.confidence > 0.20f &&
                isfinite(estimator->com.y_com))
            {
                y_com = estimator->com.y_com;
                if (y_com > 0.050f) y_com = 0.050f;
                if (y_com < -0.050f) y_com = -0.050f;
            }
            if (isfinite(v) && isfinite(omega))
            {
                float track = 2.0f * MODEL_R_HALF_TRACK;
                float m_leg = 0.5f * (MODEL_M_LEG_L + MODEL_M_LEG_R);
                float a_lat;
                if (track < 0.05f) track = 0.05f;
                a_lat = v * omega - omega2 * y_com;
                for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                {
                    float th_w = estimator->joints.leg[i].swing -
                                 ctx->state.theta_b;
                    float h_i = estimator->joints.leg[i].length *
                                fmaxf(cosf(th_w), 0.5f);
                    float coeff = (0.5f * MODEL_M_BODY + 0.5f * m_leg) *
                                  h_i / track;
                    float sign = (i == LEG_SIDE_LEFT) ? -1.0f : 1.0f;
                    float df = MATURE_TURN_LOAD_TRANSFER_GAIN * sign *
                               coeff * a_lat;
                    if (df > MATURE_TURN_LOAD_TRANSFER_MAX_N)
                        df = MATURE_TURN_LOAD_TRANSFER_MAX_N;
                    if (df < -MATURE_TURN_LOAD_TRANSFER_MAX_N)
                        df = -MATURE_TURN_LOAD_TRANSFER_MAX_N;
                    leg_ctrl->force[i] += df;
                }
            }
        }
#endif
        /* 注意: com.leg_force_diff 由左右支撑力差推出 (df ≈ (N_L-N_R)/2),
         * 再叠回左右腿支撑力等于把力差每拍放大一半, 形成额外代数正反馈环,
         * 带载时表现为高频振荡. 这里只保留观测, 不再执行. */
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
        /* 零速度指令单向持续加速保护: 仅非小陀螺、交接完成且进入稳态后。
         * 例如腿往后摆卡住时轮子持续反向加速, 超过 0.3 s 直接硬停进 DEAD。 */
        {
            float sd = isfinite(ctx->state.s_dot) ? ctx->state.s_dot : 0.0f;
            float raw_acc = (sd - m->s_dot_prev) / dt;
            float alpha = dt / (0.020f + dt);
            uint8_t gyro_mode = (ctx->work_mode == CHASSIS_WORK_GYRO) ? 1U : 0U;
            uint8_t handover_active =
                (m->io.handover && m->io.handover->started &&
                 m->io.handover->alpha < 1.0f) ? 1U : 0U;
            uint8_t zero_cmd =
                (fabsf(ctx->command.speed) < 0.05f &&
                 fabsf(ctx->ref.speed_ref) < 0.05f) ? 1U : 0U;
            if (!isfinite(raw_acc)) raw_acc = 0.0f;
            if (raw_acc > 20.0f) raw_acc = 20.0f;
            if (raw_acc < -20.0f) raw_acc = -20.0f;
            m->s_dot_accel_f += alpha * (raw_acc - m->s_dot_accel_f);
            m->s_dot_prev = sd;
            if (!gyro_mode && !handover_active && zero_cmd &&
                m->time > 1.0f && fabsf(sd) > 0.5f &&
                (sd * m->s_dot_accel_f) > 0.8f)
            {
                m->runaway_time += dt;
                if (m->runaway_time > 0.30f)
                    *m->io.hard_stop = 1U;
            }
            else
            {
                m->runaway_time = 0.0f;
            }
        }
#if STANDUP_SPEED_GUARD
        if ((isfinite(vb) && fabsf(vb) > STANDUP_SPEED_STOP) ||
            (isfinite(vg) && fabsf(vg) > STANDUP_SPEED_WHEEL_STOP))
            *m->io.hard_stop = 1U;
#endif
    }
    /* 交接速度误差限幅: 地面回摆首拍允许 ±0.6，台架路径为 ±0.12。
     * 缓交完成且 m->handover_soft_cnt>=500 (自接管起 0.5 s) 后，
     * 两条路径均放开到 ±1.0，不永久削弱稳态速度反馈。
     * 2026-12-09: 不能用 "|s_dot|<0.1 才放开" (老代码). 车带着
     * ~0.5 m/s 进来时速度项被钳在 ±1.3 N·m, 俯仰项更大, 车停不
     * 下来 -> still_time 永远为 0 -> 速度环永久弱权限 -> 一路往
     * 前冲. 改成按时间放开, 车才有刹车权限。 */
    balance->speed_err_limit =
#if CHASSIS_RECOVERY_FALL_SEQ
        /* 倒地回摆直接接管，必须从首拍允许速度状态参与完整轮腿反馈。
         * 轮矩/腿矩上限和输出差值缓交仍保持，台架路径沿用原速度门控。 */
        (handover->started &&
         (handover->alpha < 1.0f ||
          m->handover_soft_cnt < 250U)) ? GROUND_HANDOVER_SPEED_ERROR_MAX : 1.0f;
#else
        (handover->started &&
         (handover->alpha < 1.0f ||
          m->handover_soft_cnt < 250U)) ? 0.12f : 1.0f;
#endif
    /* 轮矩上限始终 3 N·m (交接/恢复/稳态一致)。 */
    balance->wheel_limit = LQR_WHEEL_TORQUE_MAX;
    /* 缓交完成且双轮承重后才允许稳态积分、LESO 与打滑降额；
     * 失去承重立即清零积分并恢复满输出权限。 */
    {
        const uint8_t handover_done =
            (!handover->started || handover->alpha >= 1.0f);
        uint8_t stable_ground = handover_done &&
            ctx->detect.on_ground[0] && ctx->detect.on_ground[1];
        uint8_t turning =
            (fabsf(ctx->ref.yaw_rate_ref) > MATURE_LESO_TURN_GATE_RAD_S ||
             fabsf(ctx->state.phi_dot) > MATURE_LESO_TURN_GATE_RAD_S ||
             fabsf(ctx->command.yaw_rate) > MATURE_LESO_TURN_GATE_RAD_S) ? 1U : 0U;
        float slip_trust = 1.0f;
        uint8_t slip_valid = 0U;

        /* 打滑降额只看模式/交接和观测器有效性, 不跟随单个触地拍的抖动:
         * 低摩擦轮子空转常伴随车体弹跳/单轮离地, 若这里复位成 1 会在
         * 接地拍重新顶满轮矩, 降额完全失效。Flight/Jump/Step/Recovery
         * 不经过本函数, 进入时 FsmCore 已复位 track_scale=1。 */
        if (handover_done && ctx->work_mode != CHASSIS_WORK_GYRO &&
            estimator != 0 && estimator->valid &&
            estimator->slip.warmup_t >= 0.15f &&
            estimator->slip.wheel[0].ready && estimator->slip.wheel[1].ready)
        {
            slip_trust = estimator->trust;
            if (!isfinite(slip_trust)) slip_trust = 1.0f;
            if (slip_trust < 0.0f) slip_trust = 0.0f;
            if (slip_trust > 1.0f) slip_trust = 1.0f;
            slip_valid = 1U;
        }
        if (!handover_done)
        {
            m->slip_track_gain = 1.0f;
        }
        else if (slip_valid)
        {
            float target = LQR_SLIP_TRACK_MIN_SCALE +
                (1.0f - LQR_SLIP_TRACK_MIN_SCALE) * slip_trust;
            if (!isfinite(target)) target = 1.0f;
            if (target < m->slip_track_gain)
            {
                /* 插入打滑: trust 本身已经过 40ms score 滤波, 这里直接跟随。 */
                m->slip_track_gain = target;
            }
            else
            {
                float step = LQR_SLIP_TRACK_RELEASE_RATE * dt;
                if (target - m->slip_track_gain > step)
                    m->slip_track_gain += step;
                else
                    m->slip_track_gain = target;
            }
        }
        else
        {
            m->slip_track_gain = 1.0f;
        }
        balance->track_scale = m->slip_track_gain;

        BalanceControl_SetIntegralEnabled(balance, stable_ground);
        /* 转向中暂挂 LESO，避免偏航旋转模型失配被误估成轮/腿扰动；
         * 退出转向前原地/直线仍由 LESO 抑制模型误差和发射扰动。 */
        BalanceControl_SetLesoEnabled(balance, stable_ground && !turning);
    }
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
        /* 防劈叉环 (13.14): 左右摆角差 -> 差动摆矩.
         * 2026-12-14: yaw 误差符号修正后劈叉根因已消除, 默认关闭;
         * 若以后实车仍出现劈叉再打开或调参. */
#if MATURE_SPLIT_ENABLE
        {
            float dth = ctx->state.theta_l[0] - ctx->state.theta_l[1];
            float dthd = ctx->state.theta_l_dot[0] - ctx->state.theta_l_dot[1];
            float absd = fabsf(dth);
            float omega = ctx->state.phi_dot;
            uint8_t gyro_mode = (ctx->work_mode == CHASSIS_WORK_GYRO) ? 1U : 0U;
            if (!isfinite(omega)) omega = 0.0f;
            float omega2 = omega * omega;
            if (omega2 > MATURE_SPIN_SPLIT_OMEGA2_MAX)
                omega2 = MATURE_SPIN_SPLIT_OMEGA2_MAX;
            if (gyro_mode)
            {
                /* 小陀螺稳态偏航由差速轮矩完成, LQR 腿摆差模清零, 只保留共模 */
                float avg = 0.5f * (virtual_input->leg_torque[0] +
                                    virtual_input->leg_torque[1]);
                virtual_input->leg_torque[0] = avg;
                virtual_input->leg_torque[1] = avg;
            }
            float split_start = gyro_mode ? 0.015f : MATURE_SPLIT_START;
            float split_kp = MATURE_SPLIT_KP +
                             MATURE_SPIN_SPLIT_KP * omega2;
            if (gyro_mode)
                split_kp = 160.0f + 8.0f * omega2;
            float split_kd = MATURE_SPLIT_KD +
                             MATURE_SPIN_SPLIT_KD * omega2;
            if (gyro_mode)
                split_kd = 6.0f + 1.5f * omega2;
            /* 死区内完全交给 LQR (保护环不出力); 超过 START 才平滑接入
             * 位置恢复 + 速度阻尼, 避免常态和 yaw/平衡 LQR 抢力矩。 */
            float dtau = 0.0f;
            if (absd > split_start)
            {
                float excess = dth - copysignf(split_start, dth);
                float w = (absd - split_start) / 0.02f;
                if (w > 1.0f) w = 1.0f;
                dtau = (split_kp * excess + split_kd * dthd) * w;
            }
            /* yaw 误差存在时放行腿摆差模 (yaw 与平衡联合控制), 仅当
             * yaw 误差小/无时要求左右腿摆同步防劈叉; 离心载荷转移补偿
             * 独立作用于腿长推力, 不受此门控影响。 */
            {
                float yaw_err = remainderf(ctx->state.phi - ctx->ref.yaw_ref, 6.28318531f);
                float yaw_rate_err = ctx->state.phi_dot - ctx->ref.yaw_rate_ref;
                float yaw_mag = fmaxf(fabsf(yaw_err), 0.20f * fabsf(yaw_rate_err));
                /* 始终限制左右腿摆差: yaw 误差不再放行大差角;
                 * 只允许很小的差角辅助转向. */
                float sync_w = 1.0f;
                (void)yaw_mag;
                /* 打滑/踩弹丸时 yaw 误差是扰动而不是主动转向: 此时失去抓地,
                 * 不能允许差模继续发散, 用低 trust 强行恢复同步保护. */
                {
                    float trust = estimator->trust;
                    if (!isfinite(trust)) trust = 0.0f;
                    if (trust < 0.65f)
                    {
                        float slip_w = (0.65f - trust) / 0.35f;
                        if (slip_w > 1.0f) slip_w = 1.0f;
                        if (slip_w > sync_w) sync_w = slip_w;
                    }
                }
                dtau *= sync_w;
            }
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
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            if (ctx->detect.cross_bank[i])
            {
                float bank_dir = (ctx->state.s_dot < -0.05f) ? -1.0f : 1.0f;
                virtual_input->wheel_torque[i] +=
                    bank_dir * CROSS_BANK_WHEEL_BIAS;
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

/* 13.7 Init: capture Return offsets before rebasing, then reconcile all
 * controller history. Joint coordinates and physical attitude remain measured. */
static void mature_init(FsmMature_t *m, ChassisCtx_t *ctx)
{
    const uint8_t landing = ctx->last_mode == CHASSIS_MODE_FLIGHT ||
                            ctx->last_mode == CHASSIS_MODE_JUMP;
    const uint8_t motion_return = landing || ctx->last_mode == CHASSIS_MODE_STEP;
    float ds = motion_return ? ctx->ref.position_ref - ctx->state.s : 0.0f;
    float speed = motion_return ? ctx->state.s_dot : 0.0f;
    float recovery_v_seed = 0.0f;
    float min_length = LEG_KIN_LEN_MAX;
    int i;
    if (ctx->last_mode == CHASSIS_MODE_RECOVERY)
    {
        recovery_v_seed = ctx->sensor.wheel_speed[0];
        if (!isfinite(recovery_v_seed)) recovery_v_seed = 0.0f;
        if (recovery_v_seed > 2.0f) recovery_v_seed = 2.0f;
        if (recovery_v_seed < -2.0f) recovery_v_seed = -2.0f;
    }
    if (!isfinite(ds)) ds = 0.0f;
    /* Flight/Jump allow 0.8 m, Step 0.5 m; both remain inside the 1 m guard. */
    const float ds_max = landing ? 0.8f : 0.5f;
    ds = fmaxf(-ds_max, fminf(ds_max, ds));
    if (!isfinite(speed)) speed = 0.0f;

    if (ctx->last_mode == CHASSIS_MODE_RECOVERY && m->io.estimator)
    {
        ChassisEstimator_RecoveryReturn(m->io.estimator, ctx);
        /* 交接瞬间保留实测轮速给速度环立即刹车, 否则车带着前冲速度
         * 但 LQR 首拍看到 s_dot=0, 只能靠姿态误差慢慢纠回来。 */
        SpeedKF_SetVelocity(&m->io.estimator->kf, recovery_v_seed);
        ctx->state.s_dot = recovery_v_seed;
    }
    else
        ChassisEstimator_RebasePosition(m->io.estimator, ctx);
    m->slip_track_gain = 1.0f;
    if (m->io.balance)
    {
        BalanceControl_SetIntegralEnabled(m->io.balance, 0U);
        m->io.balance->track_scale = 1.0f;
    }
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
    {
        float length = ctx->sensor.leg_len[i];
        if (!isfinite(length) || length < 0.9f * LEG_KIN_LEN_MIN ||
            length > 1.1f * LEG_KIN_LEN_MAX) length = LEG_NOMINAL;
        length = fmaxf(LEG_KIN_LEN_MIN, fminf(LEG_KIN_LEN_MAX, length));
        min_length = fminf(min_length, length);
        if (m->io.leg_ctrl)
        {
            m->io.leg_ctrl->gravity_ff_scale = 1.0f;
            m->io.leg_ctrl->output_scale = 1.0f;
            PIDReset(&m->io.leg_ctrl->pid[i]);
            m->io.leg_ctrl->vel_integ[i] = 0.0f;
            /* Seed the damping filter from feedback, not an artificial zero. */
            float rate = ctx->sensor.leg_len_dot[i];
            if (m->io.estimator)
                rate = m->io.estimator->joints.leg[i].length_dot;
            m->io.leg_ctrl->len_rate_f[i] = isfinite(rate) ? rate : 0.0f;
        }
        ctx->ref.leg_len_dot[i] = 0.0f;
        ctx->ref.leg_swing[i] = ctx->state.theta_l[i];
        ctx->ref.leg_swing_dot[i] = 0.0f;
    }
    if (m->io.leg_ctrl)
        m->io.leg_ctrl->vel_ref = m->io.leg_ctrl->breakaway =
            m->io.leg_ctrl->extend_assist = 0.0f;
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
    {
        ctx->ref.leg_len[i] = min_length;
        if (m->io.handover)
        {
            /* Return uses average length; Mature then selects the shorter leg.
             * Convert to projected height so the next tick cannot undo Init. */
            m->io.handover->height_ref[i] = min_length * cosf(ctx->state.theta_l[i]);
            m->io.handover->height_rate[i] = 0.0f;
        }
    }
    if (m->io.handover)
        StandupHandover_SetHeightTarget(m->io.handover, min_length);
    ctx->command.speed = ctx->command.yaw_rate = 0.0f;
    ctx->ref.speed_ref = speed;
    ctx->ref.yaw_rate_ref = 0.0f;
    if (ctx->last_mode == CHASSIS_MODE_RECOVERY)
    {
        /* 绝对航向从当前姿态开始: GYRO 模式也必须在当前 phi 上累加,
         * 不能从 0 起跳 (否则交接瞬间 yaw 误差巨大, 小陀螺转不动/劈叉). */
        ctx->ref.yaw_ref = ctx->state.phi;
    }
    ctx->ref.pitch = ctx->state.theta_b;
    ctx->ref.pitch_dot = 0.0f;
    m->s_ref = ctx->ref.position_ref = ds;
    m->s_ref_valid = 1U;
    m->speed_shaped = speed;
    m->shaped_init = 1U;
    m->land_tick = landing ? 300U : 0U;
    m->is_landing = landing;
    m->phase = FSM_MATURE_CTRL;
    m->time = 0.0f;
}

void FsmMature_Step(FsmMature_t *m, ChassisCtx_t *ctx,
                    const ChassisDetect_t *detect, float dt)
{
    if (m == 0 || ctx == 0)
        return;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    m->time += dt;
    m->output_valid = 0U;

    /* Disarmed waiting must not consume Init/landing buffer or sample a stale pose. */
    if (!m->io.armed)
        return;
    const uint8_t init_tick = m->phase == FSM_MATURE_INIT;
    if (init_tick)
        mature_init(m, ctx);

    /* 文档 13.7: 每拍全一，依次叠加 WARN、落地与过坎屏蔽。 */
    {
        uint16_t mask = 0x3FFU;
        if (detect != 0 && detect->fault == FAULT_WARN)
            mask = 0x3F2U;
        if (m->land_tick > 0U)
        {
            m->land_tick--;
            mask &= (uint16_t)~0x001U; /* m_land: 只跟速度不跟位置 */
            if (m->land_tick == 0U) m->is_landing = 0U;
        }
        if (detect != 0 && (detect->cross_bank[0] || detect->cross_bank[1]))
            mask &= 0x3FCU; /* 任一腿过坎，两腿均屏蔽位置/速度；保留 WARN 限制。 */
        if (detect != 0 && detect->fault == FAULT_WARN)
            ctx->ref.yaw_rate_ref = 0.0f;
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

    /* Entry speed is the measured landing speed; command processing resumes
     * next tick instead of immediately overwriting the Return reconciliation. */
    if (!init_tick)
        mature_tracking_update(m, dt);
    mature_position_reference(m, dt);
    mature_handover_height(m, dt);
    mature_leg_support(m, m->io.tick);
    mature_balance_output(m, dt);
}
