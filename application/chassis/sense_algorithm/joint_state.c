/**
 * @file joint_state.c
 * @brief 编码器/力矩 -> 虚拟腿状态
 */
#include "joint_state.h"
#include "joint_calibration.h"
#include "leg_kinematics.h"
#include <math.h>

void JointState_Init(void)
{
    JointCalibration_Init();
    LegKinematics_Init();
}

static void leg_update(LegSide_e side, float front, float rear,
                       float front_rate, float rear_rate,
                       float tau_front, float tau_rear, LegState_t *leg)
{
    LegVirtual_t kin;

    LegKinematics_Forward(side, front, rear, &kin);
    leg->length = kin.length;
    leg->swing = kin.swing;
    LegKinematics_Velocity(side, front, rear, front_rate, rear_rate,
                           &leg->length_dot, &leg->swing_dot);
    LegKinematics_JointToVirtual(side, front, rear, tau_front, tau_rear,
                                 &leg->force_l, &leg->moment_theta);
    leg->tau_front = tau_front;
    leg->tau_rear = tau_rear;
    leg->valid = (isfinite(kin.length) && isfinite(kin.swing) &&
                  kin.length >= LEG_KIN_LEN_MIN * 0.9f &&
                  kin.length <= LEG_KIN_LEN_MAX * 1.1f) ? 1U : 0U;
}

void JointState_Update(const float e_id[4], const float e_rate_id[4],
                       const float tau_id[4], JointState_t *out)
{
    if (e_id == 0 || e_rate_id == 0 || tau_id == 0 || out == 0)
        return;

    JointCalibration_MotorToActive(e_id, out->q_active);
    JointCalibration_MotorToActiveRate(e_rate_id, out->q_rate_active);
    JointCalibration_MotorToActiveForce(tau_id, out->tau_active);

    /* 物理右 = active[0]=thigh_L, active[1]=rocker_L1 */
    leg_update(LEG_SIDE_RIGHT,
               out->q_active[0], out->q_active[1],
               out->q_rate_active[0], out->q_rate_active[1],
               out->tau_active[0], out->tau_active[1],
               &out->leg[LEG_SIDE_RIGHT]);

    /* 物理左 = active[2]=thigh_R, active[3]=rocker_R1 */
    leg_update(LEG_SIDE_LEFT,
               out->q_active[2], out->q_active[3],
               out->q_rate_active[2], out->q_rate_active[3],
               out->tau_active[2], out->tau_active[3],
               &out->leg[LEG_SIDE_LEFT]);
}
