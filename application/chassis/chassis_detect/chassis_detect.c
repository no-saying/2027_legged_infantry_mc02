/**
 * @file chassis_detect.c
 * @brief 200 Hz 检测层 (从 chassis.c 拆出)
 */
#include "chassis_detect.h"
#include "chassis.h"

void ChassisDetect_Update(Chassis_t *c, uint32_t tick)
{
    const float ddt = 0.005f;
    float h_chassis;
    uint8_t enable_contact;
    float l0, l1, t0, t1;

    if (c == 0 || (tick % DETECT_PERIOD) != 0U)
        return;

    enable_contact = (c->ctx.mode == CHASSIS_MODE_MATURE ||
                      c->ctx.mode == CHASSIS_MODE_RECOVERY ||
                      c->ctx.mode == CHASSIS_MODE_FLIGHT ||
                      c->ctx.mode == CHASSIS_MODE_JUMP) ? 1U : 0U;
    l0 = c->estimator.joints.leg[0].length;
    l1 = c->estimator.joints.leg[1].length;
    t0 = c->estimator.joints.leg[0].swing;
    t1 = c->estimator.joints.leg[1].swing;
    h_chassis = 0.5f * (l0 * cosf(t0) + l1 * cosf(t1)) + MODEL_R_WHEEL;

    ContactDetect_Update(&c->contact, &c->estimator.joints,
                         &c->estimator.support, enable_contact,
                         (uint8_t)(c->ctx.work_mode == CHASSIS_WORK_GYRO),
                         ddt, &c->detect);
    FaultDetect_Update(&c->fault, &c->ctx.state, &c->estimator.joints,
                       &c->raw.imu, &c->virtual_input,
                       (uint8_t)c->ctx.mode, ddt, &c->detect);
    {
        uint8_t step_allowed = (chassis_balance_arm &&
                                c->ctx.mode == CHASSIS_MODE_MATURE &&
                                c->control_ready && c->estimator.valid &&
                                !ChassisHardStopActive()) ? 1U : 0U;
        StepDetect_Update(&c->step, &c->ctx.state, &c->estimator.joints,
                          c->ctx.ref.speed_ref, h_chassis, step_allowed,
                          (uint8_t)c->ctx.mode, ddt, &c->detect);
    }
    JumpWindow_Update(&c->jump, 0.0f, c->ctx.state.s_dot, 0U, 0U, ddt, &c->detect);
    {
        uint8_t bank_allowed = (chassis_balance_arm &&
                                c->ctx.mode == CHASSIS_MODE_MATURE &&
                                c->control_ready && c->estimator.valid &&
                                c->fsm.mode_time > 0.10f &&
                                fabsf(c->ctx.command.speed) > 0.05f &&
                                !ChassisHardStopActive()) ? 1U : 0U;
        CrossBank_Update(&c->bank, &c->ctx.state, &c->estimator.joints,
                         &c->estimator.odom, (uint8_t)c->ctx.mode,
                         bank_allowed, ddt, &c->detect);
    }
}
