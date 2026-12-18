/**
 * @file anti_flip.c
 * @brief 防翻保护 (文档 13.13)
 */
#include "anti_flip.h"
#include "model_generated.h"
#include <math.h>

#define AF_G            9.81f
#define AF_K_SIDE       0.5f   /* 允许内侧轮卸载到静态载荷的 50% */
#define AF_MODEL_MARGIN 0.75f  /* 式 148 模型余量 */
#define AF_HIP_COG      0.080f /* 髋到机体质心高度 */
#define AF_X_HIP        0.003f /* 纵向质心偏置 */
#define AF_SWING_START  (25.0f * 0.0174532925f)
#define AF_SWING_SPAN   (25.0f * 0.0174532925f)
#define AF_LTR_START    0.75f
#define AF_LTR_END      0.92f
#define AF_LTR_MIN      0.5f

static float af_clamp(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static float af_smoothstep(float x)
{
    x = af_clamp(x, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}

void AntiFlip_Init(AntiFlip_t *af)
{
    if (af == 0) return;
    af->initialized = 1U;
    af->last_vw_lim = 0.0f;
    af->last_ltr_weight = 1.0f;
}

void AntiFlip_Apply(AntiFlip_t *af, const AntiFlipInput *in,
                    float *speed_ref, float *yaw_rate_ref)
{
    const float m_b = MODEL_M_BODY;
    const float m_leg = MODEL_M_LEG_L;
    const float m_w = MODEL_M_WHEEL;
    const float M = m_b + 2.0f * (m_leg + m_w);
    const float W = 2.0f * MODEL_R_HALF_TRACK;
    float h_bar, H, vw_raw, vw_lim, x_bar, vw, ratio, w_ltr = 1.0f;
    uint8_t i;

    if (af == 0 || in == 0 || speed_ref == 0 || yaw_rate_ref == 0)
        return;
    if (!af->initialized)
        AntiFlip_Init(af);

    h_bar = fmaxf(in->h, 0.05f) + MODEL_R_WHEEL;
    H = (m_b * (AF_HIP_COG + h_bar) +
         2.0f * (m_leg + m_w) * h_bar * 0.5f) / M;
    if (!isfinite(H) || H < 1.0e-3f)
        return;

    /* 式 147/148: 裸乘积上限 - 偏航角加速度预算 */
    vw_raw = AF_G * W * (1.0f - AF_K_SIDE) / (2.0f * H);
    x_bar = AF_X_HIP * m_b / M;
    vw_lim = fmaxf(AF_MODEL_MARGIN * vw_raw -
                       fabsf(in->yaw_accel_cmd) * x_bar, 0.0f);

    /* 式 149: 大摆角额外降额 */
    if (isfinite(in->swing_abs_avg) && in->swing_abs_avg > AF_SWING_START)
    {
        float sc = 1.0f - (in->swing_abs_avg - AF_SWING_START) / AF_SWING_SPAN;
        vw_lim *= af_clamp(sc, 0.2f, 1.0f);
    }

    /* 式 150/151: 实测 LTR 监督 (双腿离地时跳过) */
    if (in->support_valid && in->on_ground[0] && in->on_ground[1])
    {
        float sum = in->support[0] + in->support[1];
        if (isfinite(sum) && fabsf(sum) > 1.0f)
        {
            float ltr = (in->support[0] - in->support[1]) / sum;
            float t = af_clamp((fabsf(ltr) - AF_LTR_START) /
                                   (AF_LTR_END - AF_LTR_START), 0.0f, 1.0f);
            w_ltr = 1.0f - (1.0f - AF_LTR_MIN) * af_smoothstep(t);
            vw_lim *= w_ltr;
        }
    }
    af->last_vw_lim = vw_lim;
    af->last_ltr_weight = w_ltr;

    /* 超限缩放: 小陀螺只缩平移, 其他按指数分配 (式 13.13 末尾) */
    vw = fabsf(in->speed * (*yaw_rate_ref));
    if (!isfinite(vw) || vw <= vw_lim || vw < 1.0e-4f)
        return;
    ratio = af_clamp(vw_lim / vw, 0.0f, 1.0f);
    if (in->gyro_mode)
    {
        *speed_ref *= ratio;
    }
    else
    {
        *speed_ref *= powf(ratio, 0.7f);
        *yaw_rate_ref *= powf(ratio, 0.3f);
    }
    (void)i;
}
