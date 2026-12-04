/**
 * @file balance_control.c
 * @brief 十维 LQR 实现
 */
#include "balance_control.h"
#include "leg_kinematics.h"
#include <math.h>
#include <string.h>

/* LQR 反馈增益缩放: 1.0=模型原始 K
 * 轮子行 0/1 与腿矩行 2/3 分开缩放, 避免腿太猛 */
#ifndef LQR_GAIN_SCALE_WHEEL
#define LQR_GAIN_SCALE_WHEEL 1.0f
#endif
#ifndef LQR_GAIN_SCALE_LEG
#define LQR_GAIN_SCALE_LEG 0.15f
#endif

/* K/u_d 调度的腿长下限: 低腿长区辨识平衡解退化, 用该腿长的增益 */
#ifndef LQR_SCHED_MIN
#define LQR_SCHED_MIN 0.176f
#endif

/* 误差钳位: [s, s_dot, phi, phi_dot, th_l, th_l_dot, th_r, th_r_dot, th_b, th_b_dot] */
static const float error_clamp[10] = {
    0.50f, 1.00f, 0.50f, 1.00f,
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
}

int BalanceControl_Update(BalanceControl_t *bc, const ChassisState_t *state,
                          const ChassisRef_t *ref, const float leg_len[2],
                          ChassisVirtualInput_t *out)
{
    const ChassisModel_t *model;
    float x[10], xr[10], err[10];
    int i, j;

    if (bc == 0 || state == 0 || ref == 0 || leg_len == 0 || out == 0)
        return -1;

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
            bc->valid = 0U;
            memset(out, 0, sizeof(*out));
            return -1;
        }
    }
    model = ChassisModel_Get();
    if (model == 0 || !model->valid)
    {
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
        /* 低腿长区 (125~151mm) 辨识出的平衡解是退化的 (腿力只有 8N, 撑不住
         * 车体), 那两格的增益不可靠, 实测会在抬腿时激励 ±14° 的腿摆振荡。
         * 低于 LQR_SCHED_MIN 时统一用 0.176m 那格的 K/u_d —— K 随腿长变化很缓,
         * 而腿长环仍按真实腿长工作。 */
        {
            float s0 = l0, s1 = l1;
            if (s0 < LQR_SCHED_MIN) s0 = LQR_SCHED_MIN;
            if (s1 < LQR_SCHED_MIN) s1 = LQR_SCHED_MIN;
            LQRGain_Get(s0, s1, bc->K);
            /* 平衡前馈用辨识表 (model_ud), 不用解析模型的 model->u_d:
             * 解析模型的腿矩前馈约 1.88 N·m, 辨识值为 0.48 N·m, 差 4 倍,
             * 会导致腿被持续向后推 (相当于 12.5° 的摆角偏置)。 */
            LQRUd_Get(s0, s1, bc->u_d);
        }
        /* 反馈增益缩放: 轮子行 0/1 与腿矩行 2/3 分开, 腿矩更保守 */
        for (r = 0; r < 4; r++)
        {
            float s = (r < 2) ? LQR_GAIN_SCALE_WHEEL : LQR_GAIN_SCALE_LEG;
            for (c = 0; c < 10; c++)
                bc->K[r][c] *= s;
        }
    }

    x[0] = state->s;
    x[1] = state->s_dot;
    x[2] = state->phi;
    x[3] = state->phi_dot;
    x[4] = state->theta_l[0];
    x[5] = state->theta_l_dot[0];
    x[6] = state->theta_l[1];
    x[7] = state->theta_l_dot[1];
    x[8] = state->theta_b;
    x[9] = state->theta_b_dot;

    xr[0] = ref->position_ref;
    xr[1] = ref->speed_ref;
    xr[2] = ref->yaw_ref;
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
        if (i == 2)
            e = wrap_pi(e);
        e = clampf(e, -error_clamp[i], error_clamp[i]);
        if ((ref->gain_mask & (1U << i)) == 0U)
            e = 0.0f;
        err[i] = e;
        bc->x_err[i] = e;
    }

    for (i = 0; i < 4; i++)
    {
        float sum = 0.0f;
        for (j = 0; j < 10; j++)
            sum += bc->K[i][j] * err[j];
        bc->u[i] = -sum + bc->u_d[i];
    }

    /* 输出限幅: 轮 ±4 N·m, 虚拟腿摆矩 ±12 N·m。
     * (腿矩 R 已放大到 10 重新生成 K, 腿不会再大幅摆动逼轮矩拉满) */
    out->wheel_torque[0] = clampf(bc->u[0], -4.0f, 4.0f);
    out->wheel_torque[1] = clampf(bc->u[1], -4.0f, 4.0f);
    out->leg_torque[0] = clampf(bc->u[2], -12.0f, 12.0f);
    out->leg_torque[1] = clampf(bc->u[3], -12.0f, 12.0f);

    bc->valid = 1U;
    return 0;
}
