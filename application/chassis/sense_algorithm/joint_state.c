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

    /* 当前右侧组映射假设: MJCF active[0]=thigh_R, active[1]=rocker_R1_joint */
    leg_update(LEG_SIDE_RIGHT,
               out->q_active[0], out->q_active[1],
               out->q_rate_active[0], out->q_rate_active[1],
               out->tau_active[0], out->tau_active[1],
               &out->leg[LEG_SIDE_RIGHT]);

    /* 当前左侧组映射假设: MJCF active[2]=thigh_L, active[3]=rocker_L1_joint */
    leg_update(LEG_SIDE_LEFT,
               out->q_active[2], out->q_active[3],
               out->q_rate_active[2], out->q_rate_active[3],
               out->tau_active[2], out->tau_active[3],
               &out->leg[LEG_SIDE_LEFT]);
}

int JointState_UpdateRotary(const float e_id[4], const float e_rate_id[4],
                            const float tau_id[4], uint8_t fresh,
                            JointRotationTracker *tracker, JointState_t *out)
{
    float wrapped[4], q[4];
    int i;
    if (!e_id || !e_rate_id || !tau_id || !tracker || !out)
        return -1;
    for (i = 0; i < 4; ++i)
        if (!isfinite(e_id[i]) || !isfinite(e_rate_id[i]) || !isfinite(tau_id[i]))
            fresh = 0U;
    if (!fresh)
    {
        tracker->invalid = 1U;
        return -1;
    }
    JointCalibration_RawToContinuous(e_id, wrapped);
    /* 单步限幅从 0.10 放宽到 0.35 rad: 真实运动在 1 kHz 下每拍 <0.05 rad;
     * DM 16-bit 位置在 ±12.5rad 回绕时, 25 rad ≈ 8π 的失配会表现成 ~0.133
     * rad 的假跳变, 0.10 的门限会把它判成 tracker 失效 -> 恢复硬停。
     * 0.35 仍能挡住真实的丢帧/回绕错误。 */
    if (JointRotationTracker_Update(tracker, wrapped, fresh, 0.35f, q) != 0)
        return -1;
    for (i = 0; i < 4; ++i) out->q_active[i] = q[i];
    JointCalibration_MotorToActiveRate(e_rate_id, out->q_rate_active);
    JointCalibration_MotorToActiveForce(tau_id, out->tau_active);
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
    {
        int f = i == LEG_SIDE_RIGHT ? 0 : 2;
        LegState_t *leg = &out->leg[i];
        LegVirtual_t v;
        float det;
        /* Rear coordinate is a shape coordinate, not a free rotation. */
        if (q[f+1] < 0.85f || q[f+1] > 2.65f)
            return -1;
        LegKinematics_ForwardRotary((LegSide_e)i, q[f], q[f+1], &v);
        det = v.jacobian[0][0]*v.jacobian[1][1] -
              v.jacobian[0][1]*v.jacobian[1][0];
        if (!isfinite(v.length) || !isfinite(v.swing) || !isfinite(det) ||
            v.length < 0.075f || v.length > LEG_KIN_LEN_MAX + 0.080f ||
            fabsf(det) < 1.0e-7f)
            return -1;
        leg->length = v.length;
        /* Control/handover use the physical principal angle; q retains turns. */
        leg->swing = remainderf(v.swing, 6.28318531f);
        leg->length_dot = v.jacobian[0][0]*out->q_rate_active[f] + v.jacobian[0][1]*out->q_rate_active[f+1];
        leg->swing_dot = v.jacobian[1][0]*out->q_rate_active[f] + v.jacobian[1][1]*out->q_rate_active[f+1];
        leg->tau_front = out->tau_active[f];
        leg->tau_rear = out->tau_active[f+1];
        leg->force_l = (v.jacobian[1][1]*leg->tau_front - v.jacobian[1][0]*leg->tau_rear)/det;
        leg->moment_theta = (-v.jacobian[0][1]*leg->tau_front + v.jacobian[0][0]*leg->tau_rear)/det;
        leg->valid = 1U;
    }
    return 0;
}
