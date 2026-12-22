/**
 * @file com_observer.c
 * @brief 在线质心/质量辨识 (快逼近 + 慢微调)
 */
#include "com_observer.h"
#include "leg_gravity_ff.h"
#include "gas_spring.h"
#include "model_generated.h"
#include <math.h>
#include <string.h>

#define COM_G                  9.81f
#define COM_M_NOM ((MODEL_M_BODY) + 2.0f * (MODEL_M_LEG_L + MODEL_M_WHEEL))
#define COM_M_LEG_HALF (0.5f * MODEL_M_BODY + 0.5f * (MODEL_M_LEG_L + MODEL_M_LEG_R) + MODEL_M_WHEEL)
#define COM_MASS_MIN_RATIO     0.80f
#define COM_MASS_MAX_RATIO     1.25f
#define COM_MASS_SCALE_MIN     0.85f
#define COM_MASS_SCALE_MAX     1.25f

#define COM_X_LIMIT_M          0.080f  /* 估计纵向质心偏移限幅 */
#define COM_Y_LIMIT_M          0.050f  /* 估计横向质心偏移限幅 */
#define COM_X_FAST_BAND_M      0.0030f /* 超过此变化走快环 */
#define COM_Y_FAST_BAND_M      0.0015f
#define COM_X_FAST_TAU_S       0.500f  /* 快环时间常数 */
#define COM_X_SLOW_TAU_S       2.000f  /* 慢环时间常数 */
#define COM_Y_FAST_TAU_S       0.100f
#define COM_Y_SLOW_TAU_S       1.000f
#define COM_MASS_FAST_TAU_S    0.080f
#define COM_MASS_FAST_BAND_KG  0.20f   /* 新息超过此值平滑进入快遗忘 */
#define COM_MASS_MEAS_TAU_S    0.080f  /* 质量原始观测低通, 避免支撑力高频噪声直驱 */
#define COM_PITCH_TRIM_SLEW_RAD_S 0.04f
#define COM_SWING_TRIM_SLEW_RAD_S 0.05f
#define COM_FORCE_DIFF_SLEW_N_S   60.0f
#define COM_MASS_SCALE_SLEW_PER_S 0.30f
#define COM_MASS_SLOW_TAU_S    0.800f
#define COM_RESIDUAL_TAU_S     0.200f
#define COM_CONF_TAU_S         0.050f
#define COM_X_SIGN            -1.0f    /* 残差力矩 -> x_com 方向: 前载重力摆矩残差为负, 取反 (仿真验证) */
#define COM_Y_SIGN             1.0f    /* 左右载荷差 -> y_com 方向 */
#define COM_HEIGHT_NOM_M       0.180f  /* 总质心高度估计, 用于 pitch 平衡点修正 */
#define COM_PITCH_TRIM_GAIN    1.0f
#define COM_PITCH_TRIM_MAX_RAD 0.080f
#define COM_SWING_TRIM_GAIN    0.35f
#define COM_SWING_TRIM_MAX_RAD 0.050f
#define COM_FORCE_DIFF_MAX_N   35.0f

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* 输出 slew 限制: 快环允许快速变化, 但限制变化率避免噪声直接抖腿. */
static float slew_limit(float current, float target, float max_step)
{
    float d = target - current;
    if (d > max_step) d = max_step;
    if (d < -max_step) d = -max_step;
    return current + d;
}

/* 变遗忘因子: 新息越大遗忘越快(时间常数越短), 平稳时慢速细调.
 * 返回带宽内积分权重 alpha = dt/(tau+dt); *lambda = 1-alpha 为等效
 * 逐拍遗忘因子 (与 exp(-dt/tau) 一阶等价), 便于观测/调试. */
static float forgetting_alpha(float innovation, float band, float dt,
                              float tau_fast, float tau_slow,
                              float *lambda_out)
{
    float u = fabsf(innovation) / (band + 1.0e-6f);
    float s, tau, alpha;
    if (!isfinite(u) || u < 0.0f) u = 0.0f;
    if (u > 1.0f) u = 1.0f;
    s = u * u * (3.0f - 2.0f * u); /* smoothstep: 避免门限跳变 */
    tau = tau_slow + (tau_fast - tau_slow) * s;
    alpha = dt / (tau + dt);
    if (lambda_out)
        *lambda_out = 1.0f - alpha;
    return alpha;
}

static void com_defaults(ComObserver_t *o)
{
    o->mass = COM_M_NOM;
    o->mass_f = COM_M_NOM;
    o->mass_meas_f = COM_M_NOM;
    o->mass_lambda = 0.999f;
    o->x_lambda = 0.999f;
    o->y_lambda = 0.999f;
    o->mass_scale = 1.0f;
    o->x_com = o->y_com = 0.0f;
    o->last_x_com = o->last_y_com = 0.0f;
    o->pitch_trim = o->swing_trim = 0.0f;
    o->leg_force_diff = 0.0f;
    o->confidence = 0.0f;
    o->residual_f = 0.0f;
    o->y_rate_f = 0.0f;
    o->valid = 0U;
    o->valid_ticks = 0U;
}

void ComObserver_Init(ComObserver_t *o)
{
    if (o == 0)
        return;
    memset(o, 0, sizeof(*o));
    com_defaults(o);
    o->initialized = 1U;
}

void ComObserver_Reset(ComObserver_t *o)
{
    if (o == 0)
        return;
    com_defaults(o);
    o->initialized = 1U;
}

void ComObserver_Update(ComObserver_t *o, const ChassisState_t *state,
                        const JointState_t *joints,
                        const SupportForce_t *support,
                        const IMUState_t *imu,
                        float trust, float dt)
{
    float n_l, n_r, n_tot, az, denom, m_meas;
    float res = 0.0f;
    float x_meas, y_meas;
    float conf_target = 0.0f;
    int i;
    uint8_t data_ok = 1U;

    if (o == 0)
        return;
    if (!o->initialized)
        ComObserver_Init(o);
    if (state == 0 || joints == 0 || support == 0 || imu == 0)
    {
        o->valid = 0U;
        o->confidence = 0.0f;
        return;
    }
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    if (!isfinite(trust))
        trust = 0.0f;

    /* 真实 DMMotor 力矩反馈的广义力应非零; host/异常零值时保持不动作. */
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
    {
        const LegState_t *lg = &joints->leg[i];
        if (!lg->valid || !isfinite(lg->force_l) || !isfinite(lg->moment_theta) ||
            !isfinite(lg->length) || !isfinite(lg->swing))
            data_ok = 0U;
    }
    if (fabsf(joints->leg[0].force_l) + fabsf(joints->leg[1].force_l) < 20.0f)
        data_ok = 0U;
    /* 支撑/IMU 有效即可做 CoM 辨识; slip trust 低时只缩小置信度,
     * 不能直接把重心补偿关死, 否则带载后车头一直抬不起来. */
    if (!support->valid || !imu->valid)
        data_ok = 0U;
    if (!isfinite(state->theta_b) || !isfinite(state->theta_b_dot) ||
        !isfinite(state->s_dot))
        data_ok = 0U;

    n_l = support->force[LEG_SIDE_LEFT];
    n_r = support->force[LEG_SIDE_RIGHT];
    if (!isfinite(n_l) || !isfinite(n_r))
        data_ok = 0U;
    n_tot = n_l + n_r;
    az = imu->accel_n[2];
    if (!isfinite(az))
        data_ok = 0U;
    az = clampf(az, -6.0f, 6.0f);
    denom = COM_G + az;
    if (denom < 3.0f || n_tot < 0.35f * COM_M_NOM * COM_G ||
        n_tot > 2.2f * COM_M_NOM * COM_G)
        data_ok = 0U;

    /* 在线 CoM 辨识假设准静态力平衡; 行走/加减速/小陀螺自转时惯性力
     * 会被误当成 CoM 偏置, 学出一个持续倾斜的 pitch_trim 反过来造成
     * 零指令加速。只在准静止时更新, 动态时冻结保持上次静态结果。 */
    if (data_ok &&
        (fabsf(state->s_dot) > 0.20f || fabsf(state->theta_b_dot) > 0.50f ||
         fabsf(imu->gyro[2]) > 0.50f))
    {
        o->valid = 0U;
        o->confidence += dt / (COM_CONF_TAU_S + dt) * (0.0f - o->confidence);
        o->valid_ticks = 0U;
        return;
    }
    if (!data_ok)
    {
        o->valid = 0U;
        o->confidence += dt / (COM_CONF_TAU_S + dt) * (0.0f - o->confidence);
        o->valid_ticks = 0U;
        /* 无效时把输出逐步收回, 避免陈旧偏置长期作用; 前馈 scale 回到 1. */
        o->pitch_trim += dt / (0.5f + dt) * (0.0f - o->pitch_trim);
        o->swing_trim += dt / (0.5f + dt) * (0.0f - o->swing_trim);
        o->leg_force_diff += dt / (0.5f + dt) * (0.0f - o->leg_force_diff);
        o->mass_scale += dt / (0.5f + dt) * (1.0f - o->mass_scale);
        return;
    }

    /* ---- 1. 总质量: 竖直力平衡 N_total = m (g + a_z) ---- */
    m_meas = n_tot / denom;
    m_meas = clampf(m_meas, COM_M_NOM * COM_MASS_MIN_RATIO,
                    COM_M_NOM * COM_MASS_MAX_RATIO);
    {
        float am = dt / (COM_MASS_MEAS_TAU_S + dt);
        o->mass_meas_f += am * (m_meas - o->mass_meas_f);
        m_meas = o->mass_meas_f;
    }
    {
        float alpha = forgetting_alpha(m_meas - o->mass_f, COM_MASS_FAST_BAND_KG, dt,
                                       COM_MASS_FAST_TAU_S,
                                       COM_MASS_SLOW_TAU_S,
                                       &o->mass_lambda);
        o->mass_f += alpha * (m_meas - o->mass_f);
        o->mass = o->mass_f;
    }

    /* ---- 2. 纵向 CoM: 实测重力广义摆矩 - 标称质量重力前馈 ---- */
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
    {
        const LegState_t *lg = &joints->leg[i];
        float th_w = lg->swing - state->theta_b;
        GasSpring_t gs;
        LegGravityFF_t gff;
        float mt_meas, load_n;
        GasSpring_Eval(lg->length, th_w, &gs);
        mt_meas = lg->moment_theta + gs.moment_theta;
        load_n = 0.5f * o->mass * COM_G;
        if (LegGravityFeedforward(lg->length, th_w, load_n, &gff) == 0)
            res += mt_meas - gff.moment_theta;
        else
            data_ok = 0U;
    }
    if (!data_ok)
    {
        o->valid = 0U;
        o->confidence += dt / (COM_CONF_TAU_S + dt) * (0.0f - o->confidence);
        return;
    }
    {
        float alpha_r = dt / (COM_RESIDUAL_TAU_S + dt);
        o->residual_f += alpha_r * (res - o->residual_f);
        x_meas = COM_X_SIGN * o->residual_f /
                 (o->mass * COM_G + 1.0e-3f);
        x_meas = clampf(x_meas, -COM_X_LIMIT_M, COM_X_LIMIT_M);
        {
            float dx = x_meas - o->x_com;
            float alpha = forgetting_alpha(dx, COM_X_FAST_BAND_M, dt,
                                           COM_X_FAST_TAU_S, COM_X_SLOW_TAU_S,
                                           &o->x_lambda);
            o->x_com += alpha * dx;
        }
        o->x_com = clampf(o->x_com, -COM_X_LIMIT_M, COM_X_LIMIT_M);
        o->last_x_com = o->x_com;
    }

    /* ---- 3. 横向 CoM: 左右法向支持力差 ---- */
    y_meas = COM_Y_SIGN * MODEL_R_HALF_TRACK * (n_l - n_r) / (n_tot + 1.0e-3f);
    y_meas = clampf(y_meas, -COM_Y_LIMIT_M, COM_Y_LIMIT_M);
    {
        float alpha_y = dt / (COM_RESIDUAL_TAU_S + dt);
        o->y_rate_f += alpha_y * (y_meas - o->y_rate_f);
        {
            float dy = o->y_rate_f - o->y_com;
            float alpha = forgetting_alpha(dy, COM_Y_FAST_BAND_M, dt,
                                           COM_Y_FAST_TAU_S, COM_Y_SLOW_TAU_S,
                                           &o->y_lambda);
            o->y_com += alpha * dy;
        }
        o->y_com = clampf(o->y_com, -COM_Y_LIMIT_M, COM_Y_LIMIT_M);
        o->last_y_com = o->y_com;
    }

    /* ---- 4. 映射到平衡点 / 前馈 (带输出变化率限制, 防止噪声抖腿) ---- */
    {
        float pt = clampf(COM_PITCH_TRIM_GAIN * o->x_com / COM_HEIGHT_NOM_M,
                          -COM_PITCH_TRIM_MAX_RAD, COM_PITCH_TRIM_MAX_RAD);
        float st = clampf(
            -COM_SWING_TRIM_GAIN * o->x_com /
                (0.5f * (joints->leg[0].length + joints->leg[1].length) + 1.0e-3f),
            -COM_SWING_TRIM_MAX_RAD, COM_SWING_TRIM_MAX_RAD);
        float fd = clampf(
            o->mass * COM_G * o->y_com / (2.0f * MODEL_R_HALF_TRACK + 1.0e-3f),
            -COM_FORCE_DIFF_MAX_N, COM_FORCE_DIFF_MAX_N);
        o->pitch_trim = slew_limit(o->pitch_trim, pt,
                                   COM_PITCH_TRIM_SLEW_RAD_S * dt);
        o->swing_trim = slew_limit(o->swing_trim, st,
                                   COM_SWING_TRIM_SLEW_RAD_S * dt);
        o->leg_force_diff = slew_limit(o->leg_force_diff, fd,
                                       COM_FORCE_DIFF_SLEW_N_S * dt);
        o->mass_scale = slew_limit(o->mass_scale,
                                   clampf(o->mass / COM_M_NOM,
                                          COM_MASS_SCALE_MIN, COM_MASS_SCALE_MAX),
                                   COM_MASS_SCALE_SLEW_PER_S * dt);
    }

    {
        float tconf = clampf(trust, 0.0f, 1.0f);
        if (tconf < 0.5f) tconf = 0.5f; /* 站立仍持续补偿重心 */
        conf_target = tconf *
            clampf(1.0f - fabsf(state->theta_b_dot) * 0.3f, 0.2f, 1.0f);
    }
    o->confidence += dt / (COM_CONF_TAU_S + dt) * (conf_target - o->confidence);
    if (o->valid_ticks < 1000U)
        o->valid_ticks++;
    o->valid = (o->confidence > 0.15f) ? 1U : 0U;
}
