/**
 * @file power_limit.c
 * @brief 文档 12.2~12.4 功率限制实现
 */
#include "power_limit.h"
#include <math.h>
#include <string.h>

static uint8_t g_initialized;
static uint8_t g_model_from_rk;
static uint8_t g_model_fallback;
static uint32_t g_rk_model_tick_ms;
static PowerLimitOutput_t g_last;

void PowerLimit_Init(void)
{
    PowerModel_Init();
    g_model_from_rk = 0U;
    g_model_fallback = 0U;
    g_rk_model_tick_ms = 0U;
    memset(&g_last, 0, sizeof(g_last));
    g_last.lambda = 1.0f;
    g_last.valid = 1U;
    g_initialized = 1U;
}

void PowerLimit_UseDefaultModel(void)
{
    if (!g_initialized)
        PowerLimit_Init();
    PowerModel_Init();
    g_model_from_rk = 0U;
    g_model_fallback = 0U;
    g_rk_model_tick_ms = 0U;
}

int PowerLimit_SetModel(const PowerModel6_t *model)
{
    if (!g_initialized)
        PowerLimit_Init();
    if (PowerModel_Set6(model) != 0)
        return -1;
    g_model_from_rk = 0U;
    g_model_fallback = 0U;
    g_rk_model_tick_ms = 0U;
    return 0;
}

int PowerLimit_SetModelFromRk(const PowerModel6_t *model, uint32_t now_ms)
{
    if (!g_initialized)
        PowerLimit_Init();
    /* 非法模型不覆盖当前有效模型，交给看门狗/本地兜底。 */
    if (PowerModel_Set6(model) != 0)
    {
        /* RK 下发的模型非法：退回本地默认模型，不保留可疑参数。 */
        PowerModel_Init();
        g_model_from_rk = 0U;
        g_model_fallback = 1U;
        g_rk_model_tick_ms = 0U;
        return -1;
    }
    g_model_from_rk = 1U;
    g_model_fallback = 0U;
    g_rk_model_tick_ms = now_ms;
    return 0;
}

void PowerLimit_Tick(uint32_t now_ms)
{
    if (!g_initialized)
        PowerLimit_Init();
    if (g_model_from_rk &&
        (uint32_t)(now_ms - g_rk_model_tick_ms) > POWER_LIMIT_RK_MODEL_TIMEOUT_MS)
    {
        PowerModel_Init();
        g_model_from_rk = 0U;
        g_model_fallback = 1U;
        g_rk_model_tick_ms = 0U;
    }
}

uint8_t PowerLimit_IsModelFallback(void)
{
    if (!g_initialized)
        PowerLimit_Init();
    return g_model_fallback;
}

void PowerLimit_GetModel(PowerModel6_t *model)
{
    if (!g_initialized)
        PowerLimit_Init();
    PowerModel_Get6(model);
}

float PowerLimit_ComputeLambda(const PowerModel6_t *model,
                               float v, float omega, float p_max)
{
    double A, B, C, disc, lambda;
    double c0, c5, c6, c7, c8, c11;
    double av, aw, avw;

    if (model == 0 || !isfinite(v) || !isfinite(omega) ||
        !isfinite(p_max))
        return 1.0f;

    /* 若允许功率 <= 0，无法维持任何速度，直接降到 0。 */
    if (p_max <= 0.0f)
        return 0.0f;

    c0 = model->c0;
    c5 = model->c5;
    c6 = model->c6;
    c7 = model->c7;
    c8 = model->c8;
    c11 = model->c11;
    av = fabs((double)v);
    aw = fabs((double)omega);
    avw = fabs((double)v * (double)omega);

    /* 当前速度下预测功率已经不超过 P_max，不降额。 */
    {
        double p_now = c0 + c5 * av + c6 * aw +
                       c7 * (double)v * (double)v +
                       c8 * (double)omega * (double)omega +
                       c11 * avw;
        if (p_now <= (double)p_max)
            return 1.0f;
    }

    /* P(lambda*v, lambda*omega) = A*lambda^2 + B*lambda + c0 = P_max */
    A = c7 * (double)v * (double)v +
        c8 * (double)omega * (double)omega +
        c11 * avw;
    B = c5 * av + c6 * aw;
    C = c0 - (double)p_max;

    if (fabs(A) < 1e-12) {
        if (fabs(B) < 1e-12) {
            /* 只剩常数项：c0 > Pmax 时无正根，取 0；否则取 1。 */
            lambda = (C > 0.0) ? 0.0 : 1.0;
        } else {
            lambda = -C / B;
        }
    } else {
        disc = B * B - 4.0 * A * C;
        if (disc < 0.0) {
            /* 无正实根（或数值退化）：按文档取 0。 */
            lambda = 0.0;
        } else {
            lambda = (-B + sqrt(disc)) / (2.0 * A);
        }
    }

    if (!isfinite(lambda))
        lambda = 0.0;
    if (lambda < 0.0) lambda = 0.0;
    if (lambda > 1.0) lambda = 1.0;
    return (float)lambda;
}

void PowerLimit_Evaluate(const PowerLimitInput_t *in, PowerLimitOutput_t *out)
{
    PowerModel6_t model;
    PowerLimitOutput_t tmp;
    float p_ref, p_ref_max, p_min, pmax, p_pred, lambda;
    float margin;

    if (out == 0)
        return;
    memset(&tmp, 0, sizeof(tmp));
    tmp.lambda = 1.0f;
    tmp.valid = 1U;
    if (in == 0) {
        *out = tmp;
        return;
    }

    if (!g_initialized)
        PowerLimit_Init();
    PowerModel_Get6(&model);

    p_ref = in->power_limit_w;
    if (!isfinite(p_ref) || p_ref <= 0.0f)
        p_ref = POWER_LIMIT_DEFAULT_REFEREE_W;

    switch (in->mode) {
    case POWER_LIMIT_MODE_ACCEL:
        margin = POWER_LIMIT_OVERSHOOT_ACCEL_W;
        break;
    case POWER_LIMIT_MODE_GYRO:
        margin = POWER_LIMIT_OVERSHOOT_GYRO_W;
        break;
    case POWER_LIMIT_MODE_NORMAL:
    default:
        margin = POWER_LIMIT_OVERSHOOT_NORMAL_W;
        break;
    }

    p_ref_max = p_ref + margin;
    p_min = p_ref * POWER_LIMIT_P_MIN_RATIO;
    {
        float e_pct = in->energy_valid ? in->supercap_energy_pct
                                       : POWER_LIMIT_E_CONV_PCT;
        if (!isfinite(e_pct))
            e_pct = POWER_LIMIT_E_CONV_PCT;
        if (e_pct < 0.0f) e_pct = 0.0f;
        if (e_pct > 100.0f) e_pct = 100.0f;
        pmax = p_ref + POWER_LIMIT_K_SLOPE * (e_pct - POWER_LIMIT_E_CONV_PCT);
    }
    if (pmax < p_min) pmax = p_min;
    if (pmax > p_ref_max) pmax = p_ref_max;

    /* 文档 12.2 危险能量线：剩余能量低于危险线时 Pmax 直接置零。 */
    tmp.danger_zero = 0U;
    if (in->buffer_energy_valid && isfinite(in->buffer_energy_j) &&
        in->buffer_energy_j < POWER_LIMIT_DANGER_ENERGY_J) {
        pmax = 0.0f;
        tmp.danger_zero = 1U;
    }

    p_pred = PowerModel_Predict6(&model, in->v, in->omega);
    lambda = 1.0f;

    /* 12.4：姿态异常/不允许降额时，只做观测，不限制速度指令。 */
    if (in->allow_derate) {
        lambda = PowerLimit_ComputeLambda(&model, in->v, in->omega, pmax);
    }

    tmp.lambda = lambda;
    tmp.p_pred = p_pred;
    tmp.p_max = pmax;
    tmp.p_referee = p_ref;
    tmp.limited = (lambda < 0.9999f) ? 1U : 0U;
    tmp.valid = 1U;
    tmp.model_from_rk = g_model_from_rk;
    tmp.model_fallback = g_model_fallback;
    *out = tmp;
}

void PowerLimit_Step(const PowerLimitInput_t *in, PowerLimitOutput_t *out)
{
    PowerLimitOutput_t tmp;
    if (!g_initialized)
        PowerLimit_Init();
    PowerLimit_Evaluate(in, &tmp);
    g_last = tmp;
    if (out != 0)
        *out = tmp;
}

void PowerLimit_GetLast(PowerLimitOutput_t *out)
{
    if (out == 0)
        return;
    if (!g_initialized)
        PowerLimit_Init();
    *out = g_last;
}
