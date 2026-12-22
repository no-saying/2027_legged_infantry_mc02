/**
 * @file cross_bank.c
 * @brief 过坎检测与叠加动作
 */
#include "cross_bank.h"
#include <math.h>
#include <string.h>

#define DEG2RAD 0.017453292519943295f
#define BANK_ENTER_T 0.010f
#define BANK_EXIT_T  0.180f
#define BANK_COOLDOWN 0.800f
#define BANK_LEG_REF CROSS_BANK_LEG_REF
#define BANK_WHEEL_BIAS 2.0f

void CrossBank_Init(CrossBank_t *cb)
{
    if (cb != 0)
    {
        memset(cb, 0, sizeof(*cb));
        cb->initialized = 1U;
    }
}

void CrossBank_Reset(CrossBank_t *cb)
{
    if (cb != 0)
        memset(cb, 0, sizeof(*cb));
}

void CrossBank_Update(CrossBank_t *cb, const ChassisState_t *state,
                      const JointState_t *joints, const WheelOdometry_t *odom,
                      uint8_t mode, uint8_t allowed, float dt,
                      ChassisDetect_t *detect)
{
    int i;

    if (cb == 0 || state == 0 || joints == 0 || odom == 0 || detect == 0)
        return;
    if (!cb->initialized)
        CrossBank_Init(cb);
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.005f;

    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        const LegState_t *leg = &joints->leg[i];
        float swing_dot = leg->swing_dot;
        float swing_acc = (swing_dot - cb->prev_swing_dot[i]) / dt;
        float end_acc = odom->leg_end_acc[i];
        int kick = (fabsf(swing_dot) > 2.2f) &&
                   (fabsf(swing_acc) > 75.0f) &&
                   (fabsf(end_acc) > 37.0f);
        int body = fabsf(state->theta_b) > 6.0f * DEG2RAD;
        int swing_high = fabsf(leg->swing) > 20.0f * DEG2RAD;
        int raw = kick || body || swing_high;

        cb->prev_swing_dot[i] = swing_dot;
        if (cb->cooldown[i] > 0.0f)
            cb->cooldown[i] -= dt;

        if (cb->side[i].active)
        {
            cb->side[i].time += dt;
            if (cb->side[i].time >= BANK_EXIT_T)
            {
                cb->side[i].active = 0U;
                cb->side[i].time = 0.0f;
                cb->cooldown[i] = BANK_COOLDOWN;
            }
        }
        else if (raw && mode == CHASSIS_MODE_MATURE && allowed &&
                 cb->cooldown[i] <= 0.0f)
        {
            cb->timer[i] += dt;
            if (cb->timer[i] >= BANK_ENTER_T)
            {
                cb->side[i].active = 1U;
                cb->side[i].time = 0.0f;
                cb->side[i].leg_ref = BANK_LEG_REF;
                cb->side[i].wheel_bias = BANK_WHEEL_BIAS;
                cb->side[i].pitch_bias = CROSS_BANK_PITCH_BIAS_RAD;
                cb->timer[i] = 0.0f;
            }
        }
        else
        {
            cb->timer[i] = 0.0f;
        }

        detect->cross_bank[i] = cb->side[i].active;
    }
    if (detect->cross_bank[0] || detect->cross_bank[1])
        cb->grace = 0.25f;
    else if (cb->grace > 0.0f)
        cb->grace -= dt;
    detect->cross_bank_grace = (cb->grace > 0.0f) ? 1U : 0U;
}

const CrossBankSide_t *CrossBank_Get(const CrossBank_t *cb, int side)
{
    if (cb == 0 || side < 0 || side >= CHASSIS_LEG_NUM)
        return 0;
    return &cb->side[side];
}
