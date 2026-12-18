/**
 * @file swing_feedforward.c
 * @brief 摆腿前馈 + 高度调度 (文档 8 / 15.2 / 15.5)
 */
#include "swing_feedforward.h"
#include "model_generated.h"
#include <math.h>

#define SWING_FF_G           9.81f
#define SWING_FF_H_MIN       0.100f
#define SWING_FF_H_MAX       0.330f
#define SWING_FF_HIP_COG     0.080f  /* 髋到机体质心高度, 文档 13.13 */
#define SWING_FF_SWING_MAX   0.3141593f /* 18° */
#define SWING_FF_DEMAND_ON   0.20f
#define SWING_FF_DEMAND_OFF  0.15f
#define SWING_FF_SPEED_BASE  2.8f
#define SWING_FF_H_LOW       0.20f
#define SWING_FF_H_CMD_MAX   0.33f
#define SWING_FF_A_LOW_ACC   2.2f
#define SWING_FF_A_LOW_DEC   2.5f
#define SWING_FF_A_HIGH      2.0f

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* 等效重心高度 (文档 13.13 式 146), h_bar 为含轮半径的腿高 */
static float h_cog(float h_bar)
{
    const float m_b = MODEL_M_BODY;
    const float m_leg = MODEL_M_LEG_L;
    const float m_w = MODEL_M_WHEEL;
    const float M = m_b + 2.0f * (m_leg + m_w);
    return (m_b * (SWING_FF_HIP_COG + h_bar) +
            2.0f * (m_leg + m_w) * h_bar * 0.5f) / M;
}

/* LUT(h): 0.12/0.18/0.24/0.32 */
static float swing_lut(float h)
{
    static const float hx[4] = {0.12f, 0.18f, 0.24f, 0.32f};
    static const float ly[4] = {0.5704f, 0.4612f, 0.3688f, 0.2507f};
    int i;
    if (h <= hx[0]) return ly[0];
    if (h >= hx[3]) return ly[3];
    for (i = 0; i < 3; ++i)
    {
        if (h <= hx[i + 1])
        {
            float t = (h - hx[i]) / (hx[i + 1] - hx[i]);
            return ly[i] + t * (ly[i + 1] - ly[i]);
        }
    }
    return ly[3];
}

static float swing_tau(float h)
{
    float t = clampf((h - 0.12f) / 0.20f, 0.0f, 1.0f);
    return 0.058f + t * (0.200f - 0.058f);
}

void SwingFeedforward_Reset(SwingFeedforward_t *ff)
{
    if (ff == 0) return;
    ff->prev_speed = 0.0f;
    ff->theta_ffd = 0.0f;
    ff->theta_ffd_dot = 0.0f;
    ff->gate = 0.0f;
    ff->initialized = 1U;
}

float SwingFeedforward_AccelLimit(float h, uint8_t reducing)
{
    float a_low = reducing ? SWING_FF_A_LOW_DEC : SWING_FF_A_LOW_ACC;
    float t;
    h = clampf(h, SWING_FF_H_MIN, SWING_FF_H_MAX);
    t = clampf((h - SWING_FF_H_LOW) / (SWING_FF_H_CMD_MAX - SWING_FF_H_LOW),
               0.0f, 1.0f);
    return a_low - t * (a_low - SWING_FF_A_HIGH);
}

float SwingFeedforward_SpeedLimit(float h)
{
    float ratio;
    h = clampf(h, SWING_FF_H_MIN, SWING_FF_H_MAX);
    ratio = clampf((h - SWING_FF_H_LOW) / (SWING_FF_H_CMD_MAX - SWING_FF_H_LOW),
                   0.0f, 1.0f);
    return SWING_FF_SPEED_BASE * (1.0f - 0.5f * ratio);
}

void SwingFeedforward_ShapeSpeed(float target, float speed_meas, float h, float dt,
                                 float *speed, float *acceleration)
{
    float error, n, a_stop, a_target, da, a_limit, v_limit, jerk_step;
    uint8_t reducing;
    if (!speed || !acceleration) return;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f) dt = 0.001f;
    if (!isfinite(target)) target = 0.0f;
    if (!isfinite(*speed)) *speed = 0.0f;
    if (!isfinite(*acceleration)) *acceleration = 0.0f;
    if (!isfinite(h)) h = SWING_FF_H_MIN;
    v_limit = SwingFeedforward_SpeedLimit(h);
    target = clampf(target, -v_limit, v_limit);
    reducing = target == 0.0f || target * speed_meas < 0.0f ||
               fabsf(target) < fabsf(speed_meas);
    a_limit = SwingFeedforward_AccelLimit(h, reducing);
    error = target - *speed;
    jerk_step = CHASSIS_SPEED_JERK_MAX * dt;
    /* 离散停止距离 (速度域): 当前加速度为 a，随后每拍减 J*dt，
     * 到零前的速度增量为 dt*((n+1)*a - J*dt*n*(n+1)/2)。
     * 反解允许的 a，提前收加速度，避免到目标速度时突然砍成零。 */
    n = floorf((sqrtf(1.0f + 8.0f * fabsf(error) /
                       (jerk_step * dt)) - 1.0f) * 0.5f);
    a_stop = fabsf(error) / (dt * (n + 1.0f)) + 0.5f * jerk_step * n;
    a_target = copysignf(fminf(a_limit, a_stop), error);
    da = clampf(a_target - *acceleration, -jerk_step, jerk_step);
    *acceleration = clampf(*acceleration + da, -a_limit, a_limit);
    *speed += *acceleration * dt;
    /* 高度调度的硬速度上限优先于正常轨迹的平滑约束。 */
    if (*speed > v_limit || *speed < -v_limit)
    {
        *speed = clampf(*speed, -v_limit, v_limit);
        *acceleration = 0.0f;
    }
}

void SwingFeedforward_Update(SwingFeedforward_t *ff, float speed_cmd,
                             float speed_meas, float h, float dt,
                             float *theta_ffd, float *theta_ffd_dot)
{
    float a_cmd, v_lim, a_lim, demand, theta_star, tau, theta_max, theta_geom;
    uint8_t reducing;
    const float m_leg = MODEL_M_LEG_L;
    const float m_w = MODEL_M_WHEEL;
    const float m_swing = MODEL_M_BODY + m_leg + m_w;
    const float M = MODEL_M_BODY + 2.0f * (m_leg + m_w);
    float k_l, l;

    if (ff == 0 || theta_ffd == 0 || theta_ffd_dot == 0)
        return;
    if (!ff->initialized)
        SwingFeedforward_Reset(ff);
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    if (!isfinite(speed_cmd)) speed_cmd = 0.0f;
    if (!isfinite(speed_meas)) speed_meas = 0.0f;
    if (!isfinite(h)) h = SWING_FF_H_MIN;
    h = clampf(h, SWING_FF_H_MIN, SWING_FF_H_MAX);

    /* 指令加速度: 直接取整形后速度参考的实际变化率 (式 179) */
    a_cmd = (speed_cmd - ff->prev_speed) / dt;
    ff->prev_speed = speed_cmd;

    /* 式 177: 零指令 / 反向 / 同向减速 -> 用减速加速度上限 */
    reducing = (speed_cmd == 0.0f) ||
               (speed_cmd * speed_meas < 0.0f) ||
               (fabsf(speed_cmd) < fabsf(speed_meas)) ? 1U : 0U;
    v_lim = SwingFeedforward_SpeedLimit(h);
    a_lim = SwingFeedforward_AccelLimit(h, reducing);
    a_cmd = clampf(a_cmd, -a_lim, a_lim);

    /* 几何上限 (式 180) */
    theta_geom = acosf(clampf(h / SWING_FF_H_CMD_MAX, 0.0f, 1.0f));
    theta_max = fmaxf(fminf(SWING_FF_SWING_MAX, 0.55f * theta_geom), 0.0f);

    /* 需求门控 (式 181) */
    demand = fabsf(speed_cmd - speed_meas);
    if (ff->gate > 0.0f)
    {
        if (demand < SWING_FF_DEMAND_OFF)
            ff->gate = fmaxf(0.0f, ff->gate - 3.0f * dt);
    }
    else if (demand > SWING_FF_DEMAND_ON)
    {
        ff->gate = 1.0f;
    }
    if (ff->gate > 0.0f)
    {
        float sigma = clampf((demand - SWING_FF_DEMAND_OFF) /
                                 (0.35f * v_lim - SWING_FF_DEMAND_OFF),
                             0.0f, 1.0f);
        theta_max *= sigma * ff->gate;
    }
    else
    {
        theta_max = 0.0f;
    }

    /* 腿长 LUT 增益 (式 182) */
    l = fmaxf(h, SWING_FF_H_MIN);
    k_l = h_cog(h + MODEL_R_WHEEL) * M / (SWING_FF_G * m_swing * l) *
          swing_lut(h);
    theta_star = k_l * a_cmd;
    theta_star = clampf(theta_star, -theta_max, theta_max);

    /* 一阶滤波 + 解析微分 (式 183/184) */
    tau = swing_tau(h);
    ff->theta_ffd += (dt / tau) * (theta_star - ff->theta_ffd);
    ff->theta_ffd_dot = (theta_star - ff->theta_ffd) / tau;

    *theta_ffd = ff->theta_ffd;
    *theta_ffd_dot = ff->theta_ffd_dot;
}
