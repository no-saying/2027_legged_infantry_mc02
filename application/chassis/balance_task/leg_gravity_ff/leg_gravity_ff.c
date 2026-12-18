/**
 * @file leg_gravity_ff.c
 * @brief 闭合五杆腿重力前馈 (F_l, M_theta), 推导见 leg_gravity_ff.h
 */
#include "leg_gravity_ff.h"
#include "leg_geometry.h"
#include "model_generated.h"
#include <math.h>

#define LEG_FF_G        9.81f
#define LEG_FF_L_MIN    0.100f   /* 几何拟合下限 */
#define LEG_FF_L_MAX    0.330f
#define LEG_FF_DERIV_H  0.0005f  /* phi_b'(l) 中心差分步长, m */

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* poly3 系数 c0 + c1 x + c2 x^2 + c3 x^3 的导数 */
static float poly3_derivative(const float c[4], float x)
{
    return c[1] + 2.0f * c[2] * x + 3.0f * c[3] * x * x;
}

int LegGravityFeedforward(float length, float swing_world, float load_n,
                          LegGravityFF_t *out)
{
    LegGeometry_t g, g_plus, g_minus;
    float l, th, lb, phi_b, lb_dot, phi_b_dot;
    float cos_t, sin_t, cos_tp, sin_tp;
    const float m_l = MODEL_M_LEG_L;
    const float m_w = MODEL_M_WHEEL;

    if (out == 0)
        return -1;
    if (!isfinite(length) || !isfinite(swing_world) || !isfinite(load_n))
        return -1;

    l = clampf(length, LEG_FF_L_MIN, LEG_FF_L_MAX);
    if (LegGeometry_Eval(l, &g) != 0)
        return -1;
    if (LegGeometry_Eval(l + LEG_FF_DERIV_H, &g_plus) != 0 ||
        LegGeometry_Eval(l - LEG_FF_DERIV_H, &g_minus) != 0)
        return -1;

    lb = g.lb;
    phi_b = g.phi_b;
    lb_dot = poly3_derivative(model_poly3_lb, l);
    phi_b_dot = (g_plus.phi_b - g_minus.phi_b) / (2.0f * LEG_FF_DERIV_H);

    th = swing_world;
    cos_t = cosf(th);
    sin_t = sinf(th);
    cos_tp = cosf(th + phi_b);
    sin_tp = sinf(th + phi_b);

    /* 地面反力项: 广义力 = 竖向力在 (l, theta) 方向上的投影 */
    out->load_force = load_n * cos_t;
    out->load_moment = -load_n * l * sin_t;

    /* 腿自重项 (腿质心三角形 lb/phi_b, 轮心在 l 处) */
    out->self_force = -m_l * LEG_FF_G *
                          (lb_dot * cos_tp - lb * sin_tp * phi_b_dot)
                      - m_w * LEG_FF_G * cos_t;
    out->self_moment = LEG_FF_G * (m_l * lb * sin_tp + m_w * l * sin_t);

    out->force_l = out->load_force + out->self_force;
    out->moment_theta = out->load_moment + out->self_moment;
    out->lb = lb;
    out->phi_b = phi_b;

    if (!isfinite(out->force_l) || !isfinite(out->moment_theta))
        return -1;
    return 0;
}
