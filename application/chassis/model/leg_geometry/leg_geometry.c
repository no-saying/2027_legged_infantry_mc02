/**
 * @file leg_geometry.c
 * @brief poly3 拟合求值 + 余弦定理夹角
 */
#include "leg_geometry.h"
#include "model_generated.h"
#include <math.h>
#include <stddef.h>

static float poly3_eval(const float c[4], float x)
{
    return c[0] + c[1] * x + c[2] * x * x + c[3] * x * x * x;
}

static float clamp_unit(float value)
{
    if (value > 1.0f)
        return 1.0f;
    if (value < -1.0f)
        return -1.0f;
    return value;
}

void LegGeometry_Init(void)
{
    /* 系数为编译期常量, 无需初始化。 */
}

float LegGeometry_Lb(float length)
{
    return poly3_eval(model_poly3_lb, length);
}

float LegGeometry_Lw(float length)
{
    return poly3_eval(model_poly3_lw, length);
}

float LegGeometry_Ileg(float length)
{
    float inertia = poly3_eval(model_poly3_ileg, length);
    return inertia > 1.0e-5f ? inertia : 1.0e-5f;
}

int LegGeometry_Eval(float length, LegGeometry_t *out)
{
    float lb, lw, cos_b, cos_w;

    if (out == NULL || !isfinite(length) || length <= 1.0e-4f)
        return -1;

    lb = LegGeometry_Lb(length);
    lw = LegGeometry_Lw(length);
    if (lb <= 1.0e-5f || lw <= 1.0e-5f)
        return -1;

    /* PDF 式 (5)(6): 三角形内角 */
    cos_w = (lw * lw + length * length - lb * lb) / (2.0f * lw * length);
    cos_b = (lb * lb + length * length - lw * lw) / (2.0f * lb * length);

    out->length = length;
    out->lb = lb;
    out->lw = lw;
    out->ileg = LegGeometry_Ileg(length);
    out->phi_w = acosf(clamp_unit(cos_w));
    out->phi_b = acosf(clamp_unit(cos_b));
    return 0;
}
