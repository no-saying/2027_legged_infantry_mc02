/**
 * @file balance_control.c
 * @brief 十维 LQR 实现
 */
#include "balance_control.h"

#ifndef LQR_LEG_TORQUE_MAX
#define LQR_LEG_TORQUE_MAX 12.0f   /* 虚拟摆矩硬限: 与关节 30 N·m/腿长余量匹配 */
#endif
#include "leg_kinematics.h"
#include "lqr_ident_table.h"
#include <math.h>
#include <string.h>

#ifndef LQR_WHEEL_TORQUE_MAX
#define LQR_WHEEL_TORQUE_MAX 3.0f
#endif

/* 1ms 表及行缩放，配平和候选状态记录在 lqr_ident_table.h。 */
#ifndef LQR_GAIN_SCALE_WHEEL
#define LQR_GAIN_SCALE_WHEEL 1.0f   /* 与 sim_balance.py 的 sc=[1,1,1,1] 一致 */
#endif
#ifndef LQR_GAIN_SCALE_LEG
#define LQR_GAIN_SCALE_LEG 1.0f
#endif

/* 调度区间随实际编译的表变化，候选表与固件表走相同的路径。 */
#ifndef LQR_SCHED_MIN
#define LQR_SCHED_MIN (lqr_ident_grid[0])
#endif
#ifndef LQR_SCHED_MAX
#define LQR_SCHED_MAX (lqr_ident_grid[LQR_IDENT_GRID_N - 1])
#endif

/* ---- 附加稳态积分，由 LQR_IDENT_USE_AUX_INTEGRAL 控制启用 ----
 * LQR 没有积分作用, 平衡点/前馈的微小残差会变成固定的俯仰偏置和速度漂移。
 * 接入条件按"姿态是否收敛"判断 (角速度小、腿摆接近参考), 不要求速度小——
 * 速度漂移正是要靠积分消掉的东西。条件持续 0.1 s 才接入;
 * 交接/失去承重由调用方禁止；姿态发散退出清零，输出饱和时停止同向累积。
 * 当前加载配平表将此功能关闭。 */
#ifndef LQR_INT_ENGAGE_THB
#define LQR_INT_ENGAGE_THB 0.262f /* 15°：允许推扰动后在角速度收敛时重新配平 */
#endif
#ifndef LQR_INT_RELEASE_THB
#define LQR_INT_RELEASE_THB 0.45f
#endif
#ifndef LQR_INT_ENGAGE_THBD
#define LQR_INT_ENGAGE_THBD 0.50f   /* rad/s 俯仰角速度 (与位置保持判据一致) */
#endif
#ifndef LQR_INT_ENGAGE_SWD
#define LQR_INT_ENGAGE_SWD 0.80f    /* rad/s 腿摆角速度 (与位置保持判据一致) */
#endif
#ifndef LQR_INT_ENGAGE_SW
#define LQR_INT_ENGAGE_SW 0.262f
#endif
#ifndef LQR_INT_RELEASE_THBD
#define LQR_INT_RELEASE_THBD 0.60f
#endif
#ifndef LQR_INT_RELEASE_SWD
#define LQR_INT_RELEASE_SWD 1.00f
#endif
#ifndef LQR_INT_RELEASE_SW
#define LQR_INT_RELEASE_SW 0.40f
#endif
#ifndef LQR_INT_HOLD_TICKS
#define LQR_INT_HOLD_TICKS 100U
#endif
#ifndef LQR_INT_LIMIT_SD
#define LQR_INT_LIMIT_SD 0.80f  /* 默认速度积分轮矩补偿上限 3*0.80 = 2.4 N·m */
#endif
#ifndef LQR_INT_LIMIT_THB
#define LQR_INT_LIMIT_THB 0.30f /* 默认俯仰积分腿矩补偿上限 20*0.30 = 6.0 N·m */
#endif
#ifndef LQR_INT_GAIN_SD
#define LQR_INT_GAIN_SD 3.0f
#endif
#ifndef LQR_INT_GAIN_THB
#define LQR_INT_GAIN_THB 20.0f
#endif
#ifndef LQR_IDENT_USE_AUX_INTEGRAL
#define LQR_IDENT_USE_AUX_INTEGRAL 1
#endif

/* 腿矩行缩放。配平前馈由表的 LQR_IDENT_USE_TRIM_FEEDFORWARD 控制。 */
#ifndef LQR_LEG_ROW_SCALE
#define LQR_LEG_ROW_SCALE 1.0f
#endif

/* 速度误差列 (状态 1) 的整体缩放: 调"到达目标速度的时间"。
 * 1.0 = 辨识表原值 (2026-12-15 从 1.3 回调, 避免速度项额外放大造成超调);
 * 腿行同放会让摆腿加速更猛, 但摆角/俯仰超调跟着变大。 */
#ifndef LQR_SPEED_GAIN_SCALE
#define LQR_SPEED_GAIN_SCALE 1.0f
#endif
#ifndef LQR_LEG_YAW_GAIN_SCALE
#define LQR_LEG_YAW_GAIN_SCALE 1.0f /* yaw 与平衡一起由完整 LQR 解耦控制; 小 yaw 用死区抑制 */
#endif

/* 虚拟腿矩输出符号: 与论文式 (26) 一致, Tbl>0 -> θ 增大 (腿后摆)。
 * 链: M>0 -> Jᵀ(∂θ/∂q=+1) -> τ_active>0 -> Aᵀ -> τ_motor>0 -> DM(逆时针为正)
 *     -> 主动角增大 -> θ 增大。整条链无反号, 不用再乘 -1。
 * 之前 -1 是把 couple_k·F 耦合当成了符号反, 已撤回。 */
#ifndef LQR_LEG_MOMENT_SIGN
#define LQR_LEG_MOMENT_SIGN (1.0f)
#endif

#define LQR_INT_DT LQR_IDENT_CONTROL_PERIOD_S

/* yaw 误差死区: 无跟随/Depart 模式下参考航向固定, 抑制小幅 yaw 漂移/
 * 采样噪声反复驱动左右轮差速。 */
#ifndef LQR_YAW_DEADBAND_RAD
#define LQR_YAW_DEADBAND_RAD 0.02f       /* rad, 约 1.15 deg */
#endif
#ifndef LQR_YAW_RATE_DEADBAND_RADPS
#define LQR_YAW_RATE_DEADBAND_RADPS 0.03f /* rad/s, 约 1.7 deg/s */
#endif

/* 重心偏置两级积分: LESO 快速抵消大扰动; 辅助积分在静止/低速稳态与
 * LESO 并存, 按俯仰误差大小分两档增益:
 *   大误差 (CoM 偏置明显) -> 快积分快速建立补偿;
 *   小误差 (残余漂移)     -> 慢积分微调.
 * 只在近静止时启用, 避免行驶/落地与 LESO 双积分冲突. */
#ifndef LQR_LESO_INT_GAIN_SCALE
#define LQR_LESO_INT_GAIN_SCALE 0.35f /* 小误差慢积分增益比例 */
#endif
#ifndef LQR_LESO_INT_FAST_SCALE
#define LQR_LESO_INT_FAST_SCALE 1.0f  /* 大误差快积分增益比例 */
#endif
#ifndef LQR_LESO_INT_FAST_ERR
#define LQR_LESO_INT_FAST_ERR 0.05f   /* rad (~2.9°): 超过判为大重心偏置 */
#endif
#ifndef LQR_LESO_INT_SPEED_GATE
#define LQR_LESO_INT_SPEED_GATE 0.10f /* m/s: 仅静止/低速时启用辅助积分 */
#endif

#if defined(LQR_IDENT_HAS_LESO) && LQR_IDENT_HAS_LESO
#ifndef LQR_IDENT_USE_LESO
#define LQR_IDENT_USE_LESO 1
#endif
#ifndef LQR_LESO_COM_TAU_S
#define LQR_LESO_COM_TAU_S 1.5f  /* 慢速 CoM/配平偏置分解时间常数 s */
#endif
#ifndef LQR_LESO_D_MAX_WHEEL
#define LQR_LESO_D_MAX_WHEEL 1.0f  /* 等效轮矩扰动估计限幅 N·m */
#endif
#ifndef LQR_LESO_D_MAX_LEG
#define LQR_LESO_D_MAX_LEG 3.0f   /* 等效腿摆矩扰动估计限幅 N·m */
#endif
#endif

/* 误差钳位: [s, s_dot, phi, phi_dot, th_l, th_l_dot, th_r, th_r_dot, th_b, th_b_dot]
 * 位置误差上限由 LQR_POSITION_ERROR_LIMIT 设置，速度上限为 1.00m/s。
 * 位置、速度的误差均在下方转换后的内部基底计算。
 * 钳位限制各状态的反馈请求，实际轮腿输出还取决于完整 K 和配平输入。 */
static const float error_clamp[10] = {
    LQR_POSITION_ERROR_LIMIT, 1.00f, 0.50f, 1.00f,
    0.50f, 2.00f, 0.50f, 2.00f,
    0.50f, 2.00f
};

static float wrap_pi(float angle)
{
    while (angle > 3.14159265f)
        angle -= 6.28318531f;
    while (angle < -3.14159265f)
        angle += 6.28318531f;
    return angle;
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void BalanceControl_Init(BalanceControl_t *bc)
{
    if (bc != 0)
        memset(bc, 0, sizeof(*bc));
    if (bc != 0)
    {
        bc->speed_err_limit = 1.0f; /* 默认不额外钳位; 交接期由调用方收紧 */
        bc->wheel_limit = LQR_WHEEL_TORQUE_MAX;
        bc->track_scale = 1.0f;
    }
}

void BalanceControl_SetIntegralEnabled(BalanceControl_t *bc, uint8_t enabled)
{
    if (bc == 0)
        return;
    enabled = enabled && LQR_IDENT_USE_AUX_INTEGRAL;
    bc->int_inhibit = enabled ? 0U : 1U;
    if (!enabled)
    {
        bc->i_sd = bc->i_thb = 0.0f;
        bc->int_hold = 0U;
        bc->int_on = 0U;
    }
}

void BalanceControl_SetLesoEnabled(BalanceControl_t *bc, uint8_t enabled)
{
    if (bc == 0)
        return;
    if (!enabled)
    {
        bc->leso_enabled = 0U;
        bc->leso_init = 0U;
        memset(bc->leso_x, 0, sizeof(bc->leso_x));
        memset(bc->leso_d, 0, sizeof(bc->leso_d));
        memset(bc->leso_com, 0, sizeof(bc->leso_com));
        return;
    }
    if (!bc->leso_enabled)
    {
        bc->leso_init = 0U;
        memset(bc->leso_x, 0, sizeof(bc->leso_x));
        memset(bc->leso_d, 0, sizeof(bc->leso_d));
        memset(bc->leso_com, 0, sizeof(bc->leso_com));
    }
    bc->leso_enabled = 1U;
}

/* 若增量会继续把任一通道推向限幅外，暂停该共模积分；反向卸载仍允许。 */
static float integral_candidate(float previous, float candidate, float gain,
                                float sign, float feedback0, float feedback1,
                                float output_limit)
{
    float delta = -sign * gain * (candidate - previous);
    float u0 = feedback0 - sign * gain * candidate;
    float u1 = feedback1 - sign * gain * candidate;
    if ((delta > 0.0f && (u0 > output_limit || u1 > output_limit)) ||
        (delta < 0.0f && (u0 < -output_limit || u1 < -output_limit)))
        return previous;
    return candidate;
}

/* 简单显式负反馈平衡控制 (符号明确, 不依赖辨识 K 表)。
 * 轮矩:   τ = -(Kp·θ_b + Kd·θ̇_b + Kv·s_dot + Kpp·(s-s_ref))
 * 腿摆矩: M = -(Kps·θ_w + Kd_s·θ̇_w),  θ_w = θ_leg - θ_b (世界系角)
 * 仿真验证 (L=0.19, 初始俯仰 4.6°): pitch 稳到 +1.6°, 车速 −0.036m/s。 */
#ifndef CHASSIS_SIMPLE_BALANCE
#define CHASSIS_SIMPLE_BALANCE 0   /* 用辨识 K 表(配平姿态参考) */
#endif
#ifndef SIMPLE_KP_PITCH
#define SIMPLE_KP_PITCH 80.0f
#endif
#ifndef SIMPLE_KD_PITCH
#define SIMPLE_KD_PITCH 6.0f
#endif
#ifndef SIMPLE_KV
#define SIMPLE_KV 40.0f
#endif
#ifndef SIMPLE_KP_POS
#define SIMPLE_KP_POS 5.0f
#endif
#ifndef SIMPLE_KP_SWING
#define SIMPLE_KP_SWING 60.0f
#endif
#ifndef SIMPLE_KD_SWING
#define SIMPLE_KD_SWING 2.0f
#endif

int BalanceControl_Update(BalanceControl_t *bc, const ChassisState_t *state,
                          const ChassisRef_t *ref, const float leg_len[2],
                          ChassisVirtualInput_t *out)
{
    const ChassisModel_t *model;
    /* 1kHz 热路径: 三个 10 维临时数组放静态区, 避免每拍在任务栈上
     * 分配/初始化 120 字节。本函数只在 ChassisTask 单线程调用, 无重入。 */
    static float x[10], xr[10], err[10], feedback[4];
    int i, j;
    uint8_t leso_active = 0U;
    float int_gain_sd = LQR_INT_GAIN_SD;
    float int_gain_thb = LQR_INT_GAIN_THB;
#if defined(LQR_IDENT_HAS_LESO) && LQR_IDENT_HAS_LESO
    static float leso_A[10][10], leso_B[10][4], leso_Lx[10][10], leso_Ld[4][10];
    static float leso_nx[10], leso_nd[4], leso_err[10], leso_u[4];
    static float leso_xtrim[10], leso_utrim[4], leso_trimswing[2];
#endif

    if (bc == 0 || state == 0 || ref == 0 || leg_len == 0 || out == 0)
        return -1;

#if CHASSIS_SIMPLE_BALANCE
    (void)leg_len;
    {
        float thb = state->theta_b;
        float thbd = state->theta_b_dot;
        float ep = state->s - ref->position_ref;
        float tw = -(SIMPLE_KP_PITCH * thb + SIMPLE_KD_PITCH * thbd
                     + SIMPLE_KV * state->s_dot + SIMPLE_KP_POS * ep);
        bc->u[0] = bc->u[1] = tw;
        {
            float wl = (bc->wheel_limit > 0.1f) ? bc->wheel_limit : LQR_WHEEL_TORQUE_MAX;
            tw = clampf(tw, -wl, wl);
        }
        out->wheel_torque[0] = tw;
        out->wheel_torque[1] = tw;
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            float thw = state->theta_l[i] - thb;
            float thwd = state->theta_l_dot[i] - thbd;
            float m = -(SIMPLE_KP_SWING * thw + SIMPLE_KD_SWING * thwd);
            bc->u[i + 2] = m;
            m = clampf(m, -LQR_LEG_TORQUE_MAX, LQR_LEG_TORQUE_MAX);
            out->leg_torque[i] = m;
        }
    }
    bc->valid = 1U;
    return 0;
#else

#if defined(LQR_IDENT_HAS_LESO) && LQR_IDENT_HAS_LESO
    leso_active = (LQR_IDENT_USE_LESO && bc->leso_enabled && !bc->int_inhibit) ? 1U : 0U;
    if (!leso_active)
    {
        bc->leso_init = 0U;
        memset(bc->leso_d, 0, sizeof(bc->leso_d));
        memset(bc->leso_com, 0, sizeof(bc->leso_com));
    }
#else
    (void)leso_active;
    bc->leso_enabled = 0U;
    bc->leso_init = 0U;
#endif

    /* 腿长超出拟合范围时按边界长度调度 LQR, 保证超界仍输出恢复力矩 */
    {
        float l0 = leg_len[0];
        float l1 = leg_len[1];
        if (l0 < LEG_KIN_LEN_MIN) l0 = LEG_KIN_LEN_MIN;
        if (l0 > LEG_KIN_LEN_MAX) l0 = LEG_KIN_LEN_MAX;
        if (l1 < LEG_KIN_LEN_MIN) l1 = LEG_KIN_LEN_MIN;
        if (l1 > LEG_KIN_LEN_MAX) l1 = LEG_KIN_LEN_MAX;
        if (ChassisModel_Update(l0, l1) != 0)
        {
            BalanceControl_SetIntegralEnabled(bc, 0U);
            bc->valid = 0U;
            memset(out, 0, sizeof(*out));
            return -1;
        }
    }
    model = ChassisModel_Get();
    if (model == 0 || !model->valid)
    {
        BalanceControl_SetIntegralEnabled(bc, 0U);
        bc->valid = 0U;
        memset(out, 0, sizeof(*out));
        return -1;
    }
    {
        float l0 = leg_len[0];
        float l1 = leg_len[1];
        int r, c;
        if (l0 < LEG_KIN_LEN_MIN) l0 = LEG_KIN_LEN_MIN;
        if (l0 > LEG_KIN_LEN_MAX) l0 = LEG_KIN_LEN_MAX;
        if (l1 < LEG_KIN_LEN_MIN) l1 = LEG_KIN_LEN_MIN;
        if (l1 > LEG_KIN_LEN_MAX) l1 = LEG_KIN_LEN_MAX;
        /* K/u_d 的设计区间由表的首末节点决定，区间外按端点取值。
         * 腿长环仍使用实际腿长。端点钳位本身不保证区间外闭环稳定。 */
        {
            float s0 = l0, s1 = l1;
            if (s0 < LQR_SCHED_MIN) s0 = LQR_SCHED_MIN;
            if (s1 < LQR_SCHED_MIN) s1 = LQR_SCHED_MIN;
            if (s0 > LQR_SCHED_MAX) s0 = LQR_SCHED_MAX;
            if (s1 > LQR_SCHED_MAX) s1 = LQR_SCHED_MAX;
            LQRGain_Get(s0, s1, bc->K);
            /* 读取配平输入；候选表通过 LQR_IDENT_USE_TRIM_FEEDFORWARD
             * 选择是否在下方反馈计算后叠加。 */
            LQRUd_Get(s0, s1, bc->u_d);
        }
        /* 反馈增益缩放: 轮子行 0/1 与腿矩行 2/3 分开, 腿矩更保守。
         * 仿真轮子执行器符号已修正(MJCF gear=-1, +轮矩=前进+抬头, 与实车一致),
         * 所以这里直接使用 K 表, 不再对俯仰列取反。
         * 2026-12-07: 轮子行摆角/位置/速度列的运行时缩放已全部去掉。
         * 极点检验证明摆角列 ×0.55 会把腿摆模态推到 +40 rad/s, 实车就是
         * "腿快速来回摆动后摔倒"。增益仍需结合实际配平和闭环验证。 */
        for (r = 0; r < 4; r++)
        {
            float s = (r < 2) ? LQR_GAIN_SCALE_WHEEL : LQR_GAIN_SCALE_LEG;
            for (c = 0; c < 10; c++)
            {
                bc->K[r][c] *= (c == 1) ? s * LQR_SPEED_GAIN_SCALE : s;
                if (r >= 2 && (c == 2 || c == 3))
                    bc->K[r][c] *= LQR_LEG_YAW_GAIN_SCALE;
            }
        }
    }

    /* LQR 内部状态基底约定为 [-s,-s_dot,-phi,+phi_dot,...]，与
     * tools/chassis_model/output_host.py 的 STATE_SIGNS 及辨识时对 A/B 的
     * 整体基底变换一致。MuJoCo 的 base_y 和固件里程计 s 都以前进为正；
     * 这里的负号是 LQR 状态基底约定，不是 MuJoCo 与实车的物理方向补偿。
     * 参考值也使用同一变换，保持位置、速度误差与 K 的坐标一致。 */
    x[0] = -state->s;
    x[1] = -state->s_dot;
    /* 偏航角和偏航速率按上述基底分别映射，辨识 A/B 时也使用相同变换。 */
    x[2] = -state->phi;
    x[3] = state->phi_dot;
    x[4] = state->theta_l[0];
    x[5] = state->theta_l_dot[0];
    x[6] = state->theta_l[1];
    x[7] = state->theta_l_dot[1];
    x[8] = state->theta_b;
    x[9] = state->theta_b_dot;

    xr[0] = -ref->position_ref;
    xr[1] = -ref->speed_ref;
    /* x[2] 已按内部基底取 -phi, 参考必须同样取 -yaw_ref, 否则
     * 交接/恢复时刻（施工参考=实测 phi）误差变成 -phi-yaw_ref=-2phi,
     * 轮子差动会把车甩转半圈。xr[3] 的 yaw_rate 列本身符号为正。 */
    xr[2] = -ref->yaw_ref;
    xr[3] = ref->yaw_rate_ref;
    xr[4] = ref->leg_swing[0];
    xr[5] = ref->leg_swing_dot[0];
    xr[6] = ref->leg_swing[1];
    xr[7] = ref->leg_swing_dot[1];
    xr[8] = ref->pitch;
    xr[9] = ref->pitch_dot;

    for (i = 0; i < 10; i++)
    {
        float e = x[i] - xr[i];
        float lim = error_clamp[i];
        if (i == 2)
        {
            e = wrap_pi(e);
            if (fabsf(e) < LQR_YAW_DEADBAND_RAD)
                e = 0.0f;
        }
        if (i == 3 && fabsf(e) < LQR_YAW_RATE_DEADBAND_RADPS)
            e = 0.0f;
        if (i == 1)
        {
            /* 调用方在交接阶段及完成后的短时间内收紧速度误差至 0.12。
             * 该钳位与姿态反馈、输出限幅共同影响接管动态，需整体验证。 */
            if (isfinite(bc->speed_err_limit) && bc->speed_err_limit > 0.0f &&
                bc->speed_err_limit < lim)
                lim = bc->speed_err_limit;
        }
        e = clampf(e, -lim, lim);
        if ((ref->gain_mask & (1U << i)) == 0U)
            e = 0.0f;
        err[i] = e;
        bc->x_err[i] = e;
    }

    {
        float track_scale = bc->track_scale;
        if (!isfinite(track_scale) || track_scale < 0.0f)
            track_scale = 1.0f;
        if (track_scale > 1.0f)
            track_scale = 1.0f;
        for (i = 0; i < 4; i++)
        {
            float sum = 0.0f, track_sum = 0.0f;
            for (j = 0; j < 10; j++)
            {
                float term = bc->K[i][j] * err[j];
                if (i < 2 && j < 2)
                    track_sum += term;
                else
                    sum += term;
            }
            if (i < 2)
                sum += track_scale * track_sum;
            feedback[i] = i < 2 ? -sum :
                -LQR_LEG_MOMENT_SIGN * sum * LQR_LEG_ROW_SCALE;
#if defined(LQR_IDENT_USE_TRIM_FEEDFORWARD) && LQR_IDENT_USE_TRIM_FEEDFORWARD
            /* 加载配平表采用 u = u_trim - K(x-x_ref)，参考姿态由调用方给出。
             * u_trim 与输出使用同一虚拟输入坐标，进入积分抗饱和判断前叠加。 */
            feedback[i] += bc->u_d[i];
#endif
        }
    }

    /* 稳态积分: 迟滞 + 保持计数 + 虚拟输出抗饱和 */
    {
        /* 速度积分用未经过速度误差钳位的真实速度误差: 交接/漂移时
         * speed_err_limit=±0.12 会把 err[1] 压到 0.12, 积分涨得极慢
         * (0.12/s), 刹不住 0.6 m/s 的漂移。这里单独取固件前向为正的
         * 真实速度误差 (state->s_dot - speed_ref), 限 ±0.6; 仍遵守
         * gain_mask。注意不能直接用 x[1]-xr[1]: x 的 s/s_dot 已经按
         * 模型约定取反, 用它积分会把"前进偏差 → 正向轮矩"又变回正反馈;
         * 用固件的 s_dot 才能保持 "前进偏差大 → i_sd>0 → u 减小(刹车)"。 */
        float esd = state->s_dot - ref->speed_ref;
        if (!isfinite(esd)) esd = 0.0f;
        esd = clampf(esd, -0.60f, 0.60f);
        if ((ref->gain_mask & (1U << 1)) == 0U) esd = 0.0f;
        float eth = err[8];
        float thbd = fabsf(err[9]);
        float swd = fmaxf(fabsf(err[5]), fabsf(err[7]));
        float sw = fmaxf(fabsf(err[4]), fabsf(err[6]));
        int_gain_sd = LQR_INT_GAIN_SD;
        int_gain_thb = LQR_INT_GAIN_THB;
        if (leso_active)
        {
            float sc = (fabsf(eth) > LQR_LESO_INT_FAST_ERR)
                           ? LQR_LESO_INT_FAST_SCALE
                           : LQR_LESO_INT_GAIN_SCALE;
            int_gain_sd *= sc;
            int_gain_thb *= sc;
        }
        /* LESO 负责快扰动; 仅静止/低速稳态允许辅助积分与 LESO 并存:
         * 大俯仰误差走快增益, 小误差走慢增益微调. */
        uint8_t leso_slow_int = (uint8_t)(
            leso_active &&
            isfinite(state->s_dot) && fabsf(state->s_dot) < LQR_LESO_INT_SPEED_GATE &&
            isfinite(ref->speed_ref) && fabsf(ref->speed_ref) < LQR_LESO_INT_SPEED_GATE);
        if (bc->int_inhibit || (leso_active && !leso_slow_int))
        {
            bc->int_on = 0U;
            bc->int_hold = 0U;
            bc->i_sd = bc->i_thb = 0.0f;
        }
        else if (bc->int_on)
        {
            if (fabsf(eth) > LQR_INT_RELEASE_THB ||
                thbd > LQR_INT_RELEASE_THBD ||
                swd > LQR_INT_RELEASE_SWD ||
                sw > LQR_INT_RELEASE_SW)
            {
                bc->int_on = 0U;
                bc->int_hold = 0U;
                bc->i_sd = 0.0f;
                bc->i_thb = 0.0f;
            }
        }
        else
        {
            if (fabsf(eth) < LQR_INT_ENGAGE_THB &&
                thbd < LQR_INT_ENGAGE_THBD &&
                swd < LQR_INT_ENGAGE_SWD &&
                sw < LQR_INT_ENGAGE_SW)
            {
                if (bc->int_hold < LQR_INT_HOLD_TICKS)
                    bc->int_hold++;
                if (bc->int_hold >= LQR_INT_HOLD_TICKS)
                    bc->int_on = 1U;
            }
            else
            {
                bc->int_hold = 0U;
            }
        }
        if (bc->int_on)
        {
            float track_scale = bc->track_scale;
            if (!isfinite(track_scale) || track_scale < 0.0f)
                track_scale = 1.0f;
            if (track_scale > 1.0f)
                track_scale = 1.0f;
            float next_thb = clampf(bc->i_thb + eth * LQR_INT_DT,
                                   -LQR_INT_LIMIT_THB, LQR_INT_LIMIT_THB);
            /* 打滑期间冻结速度积分, 防止轮子空转时 i_sd 继续累积;
             * 俯仰积分仍由腿摆/姿态误差决定, 不受轮子打滑影响。 */
            if (track_scale >= 0.999f)
            {
                float next_sd = clampf(bc->i_sd + esd * LQR_INT_DT,
                                      -LQR_INT_LIMIT_SD, LQR_INT_LIMIT_SD);
                bc->i_sd = integral_candidate(bc->i_sd, next_sd, int_gain_sd,
                    1.0f, feedback[0], feedback[1], LQR_WHEEL_TORQUE_MAX);
            }
            bc->i_thb = integral_candidate(bc->i_thb, next_thb, int_gain_thb,
                LQR_LEG_MOMENT_SIGN, feedback[2], feedback[3], LQR_LEG_TORQUE_MAX);
        }
    }

    for (i = 0; i < 4; i++)
    {
        if (i < 2)
        {
            /* 完整姿态反馈、表中启用的配平前馈及独立速度积分。
             * 速度积分同样属于驱动跟踪项, 打滑降额时一起缩放;
             * 其累积已在打滑期间冻结。 */
            float track_scale = bc->track_scale;
            if (!isfinite(track_scale) || track_scale < 0.0f)
                track_scale = 1.0f;
            if (track_scale > 1.0f)
                track_scale = 1.0f;
            bc->u[i] = feedback[i];
            bc->u[i] -= track_scale * int_gain_sd * bc->i_sd;
        }
        else
        {
            /* 腿矩两行采用整套 K 的耦合反馈及表中启用的配平前馈。 */
            bc->u[i] = feedback[i] -
                LQR_LEG_MOMENT_SIGN * int_gain_thb * bc->i_thb;
        }
#if defined(LQR_IDENT_HAS_LESO) && LQR_IDENT_HAS_LESO
        if (leso_active)
        {
            /* A (慢速等效 CoM/配平偏置) + C (LESO 总扰动)：
             * 将 d 分解为慢变成分 leso_com 和快变成分 d_fast，
             * 两者合计仍为 -dhat，避免双积分；慢变成分可直接观测。 */
            float alpha = LQR_INT_DT /
                (LQR_LESO_COM_TAU_S + LQR_INT_DT);
            float d = bc->leso_d[i];
            float fast;
            if (!isfinite(d)) d = 0.0f;
            bc->leso_com[i] += alpha * (d - bc->leso_com[i]);
            fast = d - bc->leso_com[i];
            bc->u[i] -= (bc->leso_com[i] + fast);
        }
#endif
    }

    /* 输出限幅: 轮 ±3 N·m, 虚拟腿摆矩 ±12 N·m (OutputMap 关节限幅 30 N·m,
     * 并给腿长环预留 3 N·m 关节力矩余量, 防止承重/长腿时被摆矩抢限幅)。
     * 轮矩上限收到 3 N·m: 6 N·m 接近 M3508 峰值, 实测有减速箱被顶伤/卡死;
     * 平衡与制动所需轮矩由完整反馈计算，达到上限时仍按此限幅执行。
     * 注意: 轮矩不取反。辨识 apply_ctrl 与 sim_balance.py 都是 u[0] -> 左轮、
     * u[1] -> 右轮 直连(物理镜像由 output_map 的 WHEEL_DIR_SIGN 处理), 且
     * 仿真闭环验证平衡。之前误加 -u 取反, 导致前倾轮子反向、正反馈跑飞, 已回退。 */
    {
        float wl = (bc->wheel_limit > 0.1f) ? bc->wheel_limit : LQR_WHEEL_TORQUE_MAX;
        out->wheel_torque[0] = clampf(bc->u[0], -wl, wl);
        out->wheel_torque[1] = clampf(bc->u[1], -wl, wl);
    }
    out->leg_torque[0] = clampf(bc->u[2], -LQR_LEG_TORQUE_MAX, LQR_LEG_TORQUE_MAX);
    out->leg_torque[1] = clampf(bc->u[3], -LQR_LEG_TORQUE_MAX, LQR_LEG_TORQUE_MAX);

#if defined(LQR_IDENT_HAS_LESO) && LQR_IDENT_HAS_LESO
    if (leso_active)
    {
        float l_avg = 0.5f * (leg_len[0] + leg_len[1]);
        float trim_pitch = 0.0f, trim_swing = 0.0f;
        if (l_avg < LEG_KIN_LEN_MIN) l_avg = LEG_KIN_LEN_MIN;
        if (l_avg > LEG_KIN_LEN_MAX) l_avg = LEG_KIN_LEN_MAX;
        if (l_avg < LQR_SCHED_MIN) l_avg = LQR_SCHED_MIN;
        if (l_avg > LQR_SCHED_MAX) l_avg = LQR_SCHED_MAX;
        LQRGain_GetLeso(l_avg, l_avg, leso_A, leso_B, leso_Lx, leso_Ld);

        /* A/B 是围绕加载配平工作点的偏差模型:
         *   (x(k+1)-x_trim) = A (x(k)-x_trim) + B ((u(k)-u_trim) + d(k))
         * 必须减掉当前腿长的配平状态/输入，否则观测器会把恒定的配平
         * 重力/气弹簧项误当成 ~6 N·m 腿矩扰动。 */
        LQRTrim_Get(l_avg, l_avg, &trim_pitch, &trim_swing);
        (void)trim_swing;
        LQRTrimLegs_Get(l_avg, l_avg, leso_trimswing);
        LQRUd_Get(l_avg, l_avg, leso_utrim);
        memset(leso_xtrim, 0, sizeof(leso_xtrim));
        /* 偏航角/角速度的配平状态取当前参考, 不能固定为 0: 观测器内部状态
         * 基底 x[2] = -phi, x[3] = +phi_dot; 若 trim 固定为 0, 任何非零
         * 偏航角 (如起身后车体朝 -90°) 都会被 LESO 当成偏差, 经 Ld 积累成
         * 虚假的偏航轮矩扰动, 导致稳态偏航漂移和左右腿剪刀式发散。
         * 参考角先折到当前 phi 最近的分支 (±π 处 phi 会跳变 2π, trim
         * 同步平移后 x-xtrim 连续, LESO 的状态偏差不受影响)。 */
        {
            float yaw_trim = ref->yaw_ref;
            if (!isfinite(yaw_trim)) yaw_trim = 0.0f;
            if (isfinite(state->phi))
            {
                while (yaw_trim - state->phi > 3.14159265f)
                    yaw_trim -= 6.28318531f;
                while (yaw_trim - state->phi < -3.14159265f)
                    yaw_trim += 6.28318531f;
            }
            leso_xtrim[2] = -yaw_trim;
        }
        leso_xtrim[3] = ref->yaw_rate_ref;
        leso_xtrim[4] = leso_trimswing[0];
        leso_xtrim[6] = leso_trimswing[1];
        leso_xtrim[8] = trim_pitch;

        if (!bc->leso_init)
        {
            for (i = 0; i < 10; i++)
                bc->leso_x[i] = x[i] - leso_xtrim[i];
            memset(bc->leso_d, 0, sizeof(bc->leso_d));
            memset(bc->leso_com, 0, sizeof(bc->leso_com));
            bc->leso_init = 1U;
        }
        /* 离散 LESO: Xhat_{k+1}=Ae Xhat_k+Be (u_k-u_trim)
         *           +Le(y_k-Ce Xhat_k)，y=x-x_trim。
         * 用当前实测 x 和实际下发 (限幅后) 的虚拟输入更新。 */
        memcpy(leso_u, out->wheel_torque, 2 * sizeof(float));
        memcpy(leso_u + 2, out->leg_torque, 2 * sizeof(float));
        for (i = 0; i < 10; i++)
            leso_err[i] = (x[i] - leso_xtrim[i]) - bc->leso_x[i];
        for (i = 0; i < 10; i++)
        {
            float acc = 0.0f;
            for (j = 0; j < 10; j++)
                acc += leso_A[i][j] * bc->leso_x[j];
            for (j = 0; j < 4; j++)
                acc += leso_B[i][j] *
                       ((leso_u[j] - leso_utrim[j]) + bc->leso_d[j]);
            for (j = 0; j < 10; j++)
                acc += leso_Lx[i][j] * leso_err[j];
            leso_nx[i] = acc;
        }
        for (i = 0; i < 4; i++)
        {
            float acc = bc->leso_d[i];
            for (j = 0; j < 10; j++)
                acc += leso_Ld[i][j] * leso_err[j];
            if (!isfinite(acc))
                acc = 0.0f;
            if (acc > LQR_LESO_D_MAX_WHEEL && i < 2)
                acc = LQR_LESO_D_MAX_WHEEL;
            if (acc < -LQR_LESO_D_MAX_WHEEL && i < 2)
                acc = -LQR_LESO_D_MAX_WHEEL;
            if (acc > LQR_LESO_D_MAX_LEG && i >= 2)
                acc = LQR_LESO_D_MAX_LEG;
            if (acc < -LQR_LESO_D_MAX_LEG && i >= 2)
                acc = -LQR_LESO_D_MAX_LEG;
            leso_nd[i] = acc;
        }
        memcpy(bc->leso_x, leso_nx, sizeof(bc->leso_x));
        memcpy(bc->leso_d, leso_nd, sizeof(bc->leso_d));
    }
#endif

    bc->valid = 1U;
    return 0;
#endif /* CHASSIS_SIMPLE_BALANCE */
}
