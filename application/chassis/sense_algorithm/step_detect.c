/**
 * @file step_detect.c
 * @brief 上台阶检测
 */
#include "step_detect.h"
#include <math.h>

#define DEG2RAD 0.017453292519943295f
#define STEP_DEBOUNCE 0.020f

void StepDetect_Init(StepDetect_t *sd)
{
    if (sd != 0)
        sd->timer = 0.0f, sd->initialized = 1U;
}

void StepDetect_Update(StepDetect_t *sd, const ChassisState_t *state,
                       const JointState_t *joints, float s_ref, float h_chassis,
                       uint8_t step_allowed, uint8_t mode, float dt,
                       ChassisDetect_t *detect)
{
    int necessary, primary, secondary, event;

    if (sd == 0 || state == 0 || joints == 0 || detect == 0)
        return;
    if (!sd->initialized)
        StepDetect_Init(sd);
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.005f;

    necessary = (mode == CHASSIS_MODE_MATURE) && (h_chassis > 0.30f) && step_allowed;
    primary = (fabsf(state->theta_b) > 6.0f * DEG2RAD) ||
              (fabsf(state->theta_l[0]) > 14.0f * DEG2RAD) ||
              (fabsf(state->theta_l[1]) > 14.0f * DEG2RAD);
    secondary = (fabsf(state->theta_b_dot) > 10.0f * DEG2RAD) &&
                ((fabsf(s_ref - state->s) > 0.20f) || (fabsf(s_ref) > 0.20f));
    event = necessary && primary && secondary;

    if (event)
        sd->timer += dt;
    else
        sd->timer = 0.0f;

    if (sd->timer >= STEP_DEBOUNCE)
    {
        detect->need_step = 1U;
        detect->step_type = CHASSIS_STEP_ONESTEP;
        sd->timer = 0.0f;
    }
    else
    {
        detect->need_step = 0U;
    }
    detect->step_allowed = step_allowed;
}
