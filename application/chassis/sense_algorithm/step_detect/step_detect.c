/**
 * @file step_detect.c
 * @brief 上台阶检测
 */
#include "step_detect.h"
#include <math.h>

#define DEG2RAD 0.017453292519943295f
#define STEP_DEBOUNCE 0.080f

void StepDetect_Init(StepDetect_t *sd)
{
    if (sd != 0)
        sd->timer = 0.0f, sd->initialized = 1U;
}

void StepDetect_Update(StepDetect_t *sd, const ChassisState_t *state,
                       const JointState_t *joints, float speed_ref,
                       float h_chassis, uint8_t step_allowed, uint8_t mode,
                       float dt, ChassisDetect_t *detect)
{
    int necessary, doc_primary, doc_secondary, doc_event;
    int stall_event, event;
    float leg_tilt;
    (void)joints;
    (void)h_chassis;

    if (sd == 0 || state == 0 || joints == 0 || detect == 0)
        return;
    if (!sd->initialized)
        StepDetect_Init(sd);
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.005f;

    necessary = (mode == CHASSIS_MODE_MATURE) && step_allowed;
    leg_tilt = fmaxf(fabsf(state->theta_l[0]), fabsf(state->theta_l[1]));
    /* 文档 11.3: 高姿态轮子被台阶顶住 */
    doc_primary = (fabsf(state->theta_b) > 6.0f * DEG2RAD) &&
                  (leg_tilt > 14.0f * DEG2RAD);
    doc_secondary = (fabsf(state->theta_b_dot) > 10.0f * DEG2RAD) ||
                    (fabsf(speed_ref - state->s_dot) > 0.20f &&
                     fabsf(speed_ref) > 0.20f) ||
                    (fabsf(state->theta_b) > 12.0f * DEG2RAD) ||
                    (leg_tilt > 20.0f * DEG2RAD);
    doc_event = doc_primary && doc_secondary;

    /* 低姿态 20 cm 台阶: 车头/轮抵住立面, 有前进指令但实际速度掉到 0,
     * 同时车体被挡出明显俯仰。只在 Mature + 允许时启用。 */
    stall_event = (fabsf(speed_ref) > 0.20f) &&
                  (fabsf(state->s_dot) < 0.08f) &&
                  (fabsf(speed_ref - state->s_dot) > 0.15f) &&
                  (fabsf(state->theta_b) > 5.0f * DEG2RAD);
    event = necessary && (fabsf(speed_ref) > 0.20f) &&
            (fabsf(state->s_dot) < 0.12f) && (doc_event || stall_event);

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
