/**
 * @file power_model.c
 * @brief 底盘功率模型实现（文档第 12 章 / 附录）
 */
#include "power_model.h"
#include <math.h>
#include <string.h>

/* 参考文档附录辨识结果，先作为占位默认值。
 * TODO: 实车辨识完成后替换为此处默认系数，或运行时调用 PowerModel_Set6()。 */
static PowerModel6_t g_default6 = {
    0.218199f,   /* c0 */
    13.085010f,  /* c5 |v| */
    3.755907f,   /* c6 |omega| */
    7.724018f,   /* c7 v^2 */
    0.287786f,   /* c8 omega^2 */
    4.723325f    /* c11 |v*omega| */
};

/* 附录完整 12 项占位系数（当前控制只使用 6 项稳态模型）。 */
static PowerModel12_t g_default12 = {
    0.218199f,   /* c0 */
    37.554289f,  /* c1 v*a */
    0.900376f,   /* c2 omega*alpha */
    3.747340f,   /* c3 a^2 */
    0.053352f,   /* c4 alpha^2 */
    13.085010f,  /* c5 |v| */
    3.755907f,   /* c6 |omega| */
    7.724018f,   /* c7 v^2 */
    0.287786f,   /* c8 omega^2 */
    10.022177f,  /* c9 |a| */
    0.000000f,   /* c10 |alpha| */
    4.723325f    /* c11 |v*omega| */
};

static PowerModel6_t g_model6;
static uint8_t g_model6_initialized;

static int valid_6(const PowerModel6_t *m)
{
    if (m == 0)
        return 0;
    if (!isfinite(m->c0) || !isfinite(m->c5) || !isfinite(m->c6) ||
        !isfinite(m->c7) || !isfinite(m->c8) || !isfinite(m->c11))
        return 0;
    if (m->c0 < 0.0f || m->c5 < 0.0f || m->c6 < 0.0f ||
        m->c7 < 0.0f || m->c8 < 0.0f || m->c11 < 0.0f)
        return 0;
    return 1;
}

void PowerModel_Init(void)
{
    g_model6 = g_default6;
    g_model6_initialized = 1U;
}

void PowerModel_GetDefault6(PowerModel6_t *out)
{
    if (out != 0)
        *out = g_default6;
}

void PowerModel_GetDefault12(PowerModel12_t *out)
{
    if (out != 0)
        *out = g_default12;
}

int PowerModel_Set6(const PowerModel6_t *model)
{
    if (!valid_6(model))
        return -1;
    g_model6 = *model;
    g_model6_initialized = 1U;
    return 0;
}

void PowerModel_Get6(PowerModel6_t *out)
{
    if (out == 0)
        return;
    if (!g_model6_initialized)
        PowerModel_Init();
    *out = g_model6;
}

float PowerModel_Predict6(const PowerModel6_t *model, float v, float omega)
{
    float av, aw, abs_vw, p;
    if (!valid_6(model))
        return 0.0f;
    if (!isfinite(v)) v = 0.0f;
    if (!isfinite(omega)) omega = 0.0f;
    av = fabsf(v);
    aw = fabsf(omega);
    abs_vw = fabsf(v * omega);
    p = model->c0 + model->c5 * av + model->c6 * aw +
        model->c7 * v * v + model->c8 * omega * omega +
        model->c11 * abs_vw;
    if (!isfinite(p))
        return 0.0f;
    return p;
}

float PowerModel_Predict12(const PowerModel12_t *model,
                           float v, float omega, float a, float alpha)
{
    float abs_v, abs_w, abs_vw, p;
    if (model == 0)
        return 0.0f;
    if (!isfinite(v)) v = 0.0f;
    if (!isfinite(omega)) omega = 0.0f;
    if (!isfinite(a)) a = 0.0f;
    if (!isfinite(alpha)) alpha = 0.0f;
    abs_v = fabsf(v);
    abs_w = fabsf(omega);
    abs_vw = fabsf(v * omega);
    p = model->c0 + model->c1 * v * a + model->c2 * omega * alpha +
        model->c3 * a * a + model->c4 * alpha * alpha +
        model->c5 * abs_v + model->c6 * abs_w +
        model->c7 * v * v + model->c8 * omega * omega +
        model->c9 * fabsf(a) + model->c10 * fabsf(alpha) +
        model->c11 * abs_vw;
    if (!isfinite(p))
        return 0.0f;
    return p;
}
