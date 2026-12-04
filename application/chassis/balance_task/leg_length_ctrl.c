/**
 * @file leg_length_ctrl.c
 * @brief 腿长 PID + 重力前馈
 *
 * 注意: PDF 里的 Kd 很大是因为其 PID 未乘控制周期; 本工程 PID 使用 dt,
 * 因此 Kd 需要按实际周期重新整定, 这里给的是 1 kHz 下的初始值。
 */
#include "leg_length_ctrl.h"
#include "leg_kinematics.h"
#include "model_generated.h"
#include <math.h>
#include <string.h>

#define LEG_F_MIN (-100.0f)
#define LEG_F_MAX (400.0f)
/* 机械安全上限: 超过后禁止向外推力 (拟合上限 0.330, 留 10mm 余量) */
#define LEG_HARD_MAX (0.320f)

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void LegLengthCtrl_Init(LegLengthCtrl_t *ll)
{
    PID_Init_Config_s cfg = {
        .Kp = 2000.0f,
        .Ki = 120.0f,
        .Kd = 30.0f,
        .MaxOut = LEG_F_MAX,
        .MaxOut_ = LEG_F_MIN,
        .IntegralLimit = 40.0f,
        .DeadBand = 0.0005f,
        .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
    };
    int i;

    if (ll == 0)
        return;
    memset(ll, 0, sizeof(*ll));
    ll->gravity_scale = 0.0f;   /* 默认关: 由 chassis_gravity_ff_scale 显式打开 */
    for (i = 0; i < CHASSIS_LEG_NUM; i++)
        PIDInit(&ll->pid[i], &cfg);
}

float LegLengthCtrl_Update(LegLengthCtrl_t *ll, int side,
                           const LegState_t *leg, float length_ref, float dt)
{
    float pid_out, gravity_ff, mass, force;

    if (ll == 0 || leg == 0 || side < 0 || side >= CHASSIS_LEG_NUM)
        return 0.0f;
    if (!isfinite(length_ref) || !isfinite(leg->length) || !isfinite(dt) ||
        dt <= 0.0f || dt > 0.05f)
        return 0.0f;

    /* 腿长参考限制在动力学拟合范围内, 但绝不允许把参考钳到"比实测更远":
     * 实测已低于 LEG_KIN_LEN_MIN 时, 若把参考钳到 MIN, 会产生几十毫米的
     * 固定误差, PID + 重力前馈一起把腿一路推到机械限位 (实测 130mm 的腿
     * 在 1s 内冲到 341mm)。已越界时只允许保持, 不再外推。 */
    {
        float lo = LEG_KIN_LEN_MIN;
        float hi = LEG_KIN_LEN_MAX;
        if (leg->length < lo) lo = leg->length;
        if (leg->length > hi) hi = leg->length;
        if (length_ref < lo) length_ref = lo;
        if (length_ref > hi) length_ref = hi;
    }

    /* 注意: 这里不再因 leg->valid==0 而放弃控制。
     * 腿长超出 0.125~0.330 时动力学拟合无效, 但正是要靠 PID 把腿拉回范围内,
     * 否则真机一旦越界就永久失去控制能力。 */
    pid_out = PIDCalculateWithDt(&ll->pid[side], leg->length, length_ref, dt);

    /* 重力前馈: 把机体重量分摊到两条腿 */
    mass = 0.5f * MODEL_M_BODY + MODEL_M_LEG_L + MODEL_M_WHEEL;
    gravity_ff = mass * 9.81f / fmaxf(cosf(leg->swing), 0.5f);

    force = clampf(pid_out + ll->gravity_scale * gravity_ff, LEG_F_MIN, LEG_F_MAX);

    /* 硬保护: 腿长超过机械安全上限时禁止任何向外的推力, 只允许收腿。
     * 实测短腿长下腿长环会失去稳定, 一路满推力把腿伸到 380mm 把车体顶飞;
     * 这条保护保证接近机械限位时绝不会再往外顶。 */
    if (leg->length > LEG_HARD_MAX && force > 0.0f)
        force = 0.0f;
    ll->force[side] = force;
    return force;
}
