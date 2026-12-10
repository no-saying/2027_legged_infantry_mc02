/**
 * @file output_map.c
 * @brief 输出链实现
 */
#include "output_map.h"
#include "leg_kinematics.h"
#include "joint_calibration.h"
#include "wheel_odometry.h"
#include <math.h>

#define JOINT_TORQUE_MAX 40.0f

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* (l, θ) 耦合解耦系数 k(l), 单位 N·m/N。
 *
 * 腿长力 F 与摆矩 M 通过 (l,θ) 质量矩阵的非对角项耦合:
 *     [l̈; θ̈] = M_y⁻¹ [F; M]
 * 只给 F(F=80N 撑腿)会产生 3~5 rad/s² 的 θ̈, 腿被甩出去。
 * 要"动腿长但摆角不变", 必须同时施加 M_comp = k(l)·F 使 θ̈=0:
 *     k(l) = -(M_y⁻¹)[1][0] / (M_y⁻¹)[1][1]
 * 由 mujoco 有限差分实测并二次拟合 (0.15~0.30m)。 */
static float couple_k(float l)
{
    if (l < 0.125f) l = 0.125f;
    if (l > 0.330f) l = 0.330f;
    return 9.7898608f * l * l * l - 10.2224737f * l * l
         + 2.9211255f * l - 0.3193604f;
}

/* 反方向解耦系数 k2(l): 给摆矩 M 时补偿腿长力 F_comp = k2(l)·M, 使 l̈=0。
 * k2 = -(∂θ̈/∂F)/(∂l̈/∂F)。实测 ∂l̈/∂F 在 0.26m 以上变为负值(模型不可信),
 * 因此只取 0.15~0.23 的实测值做线性插值, 并对结果限幅。 */
static float couple_k2(float l)
{
    /* 实测点: 0.15:-2.67  0.18:-1.78  0.20:-2.97  0.23:-6.36 */
    static const float lt[4] = {0.15f, 0.18f, 0.20f, 0.23f};
    static const float kt[4] = {-2.671f, -1.777f, -2.967f, -6.357f};
    float k;
    int i;
    if (l <= lt[0]) k = kt[0];
    else if (l >= lt[3]) k = kt[3];
    else
    {
        k = kt[3];
        for (i = 0; i < 3; i++)
        {
            if (l < lt[i + 1])
            {
                float t = (l - lt[i]) / (lt[i + 1] - lt[i]);
                k = kt[i] + t * (kt[i + 1] - kt[i]);
                break;
            }
        }
    }
    if (k < -8.0f) k = -8.0f;
    if (k > -0.5f) k = -0.5f;
    /* 目前关闭: 实测 k2(l) 在 0.18~0.23 非单调 (-1.78/-2.97/-6.36),
     * 补偿在 0.20m 以上反而使 l̈ 从 +7.8 恶化到 -14, 不可用。
     * 摆矩对腿长的扰动改由腿长环自身抑制。等重新做机构辨识后再启用。 */
    (void)k;
    return 0.0f;
}

void OutputMap_Init(void)
{
    /* 无状态 */
}

static int output_apply(const JointState_t *joints, const LegLengthCtrl_t *leg_ctrl,
                    const ChassisVirtualInput_t *u,
                    DJIMotorInstance *wheels[CHASSIS_WHEEL_NUM],
                    DMMotorInstance *legs[4], uint8_t enable, uint8_t rotary)
{
    float tau_front_l, tau_rear_l, tau_front_r, tau_rear_r;
    float tau_active[4], tau_id[4];
    int i;

    if (!enable || joints == 0 || leg_ctrl == 0 || u == 0 ||
        wheels == 0 || legs == 0)
        return -1;
    if (rotary)
    {
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            if (!isfinite(leg_ctrl->force[i]) || !isfinite(u->leg_torque[i]) ||
                !isfinite(u->wheel_torque[i]))
                return -1;
        for (i = 0; i < 4; ++i)
            if (!isfinite(joints->q_active[i]) || !isfinite(joints->q_rate_active[i]))
                return -1;
    }

    /* 腿长/摆角动态解耦 (已拟合的 k(l)):
     * 机构质量矩阵非对角, 给腿长力 F 会同时产生 θ̈。按 k(l) 同时施加
     * M_comp = k(l)·F 抵消 F 对摆角的激励, 这样腿长环和摆角 PD 在
     * (l, θ) 坐标里互不打架。注意 k2 (M->l 方向) 实测非单调, 未启用。
     *
     * 符号修正 (2026-12-06): 实测伸腿力 F 把摆角往**负(前摆)**方向推,
     * 而拟合的 couple_k<0, 原来 m += couple_k·F 等于往同一个方向再加,
     * 净力矩 -9 N·m 量级把腿摆压到 -16° (后漂根源)。改成 -= 后补偿
     * 方向反过来, 抵消 F 的摆角激励。 */
    {
        float m_r = u->leg_torque[LEG_SIDE_RIGHT];
        float m_l = u->leg_torque[LEG_SIDE_LEFT];
        float l_r = joints->leg[LEG_SIDE_RIGHT].length;
        float l_l = joints->leg[LEG_SIDE_LEFT].length;
        if (isfinite(l_r))
            m_r -= couple_k(l_r) * leg_ctrl->force[LEG_SIDE_RIGHT];
        if (isfinite(l_l))
            m_l -= couple_k(l_l) * leg_ctrl->force[LEG_SIDE_LEFT];

        /* 当前右侧组映射假设: MJCF active[0]=thigh_R, active[1]=rocker_R1_joint */
        if (rotary)
        {
            LegVirtual_t kr, kl;
            LegKinematics_ForwardRotary(LEG_SIDE_RIGHT, joints->q_active[0], joints->q_active[1], &kr);
            LegKinematics_ForwardRotary(LEG_SIDE_LEFT, joints->q_active[2], joints->q_active[3], &kl);
            tau_front_r = kr.jacobian[0][0]*leg_ctrl->force[LEG_SIDE_RIGHT] + kr.jacobian[1][0]*m_r;
            tau_rear_r = kr.jacobian[0][1]*leg_ctrl->force[LEG_SIDE_RIGHT] + kr.jacobian[1][1]*m_r;
            tau_front_l = kl.jacobian[0][0]*leg_ctrl->force[LEG_SIDE_LEFT] + kl.jacobian[1][0]*m_l;
            tau_rear_l = kl.jacobian[0][1]*leg_ctrl->force[LEG_SIDE_LEFT] + kl.jacobian[1][1]*m_l;
        }
        else
        {
        LegKinematics_VirtualToJoint(LEG_SIDE_RIGHT,
                                     joints->q_active[0], joints->q_active[1],
                                     leg_ctrl->force[LEG_SIDE_RIGHT],
                                     m_r,
                                     &tau_front_r, &tau_rear_r);
        /* 当前左侧组映射假设: MJCF active[2]=thigh_L, active[3]=rocker_L1_joint */
        LegKinematics_VirtualToJoint(LEG_SIDE_LEFT,
                                     joints->q_active[2], joints->q_active[3],
                                     leg_ctrl->force[LEG_SIDE_LEFT],
                                     m_l,
                                     &tau_front_l, &tau_rear_l);
        }
    }

    tau_front_r = clampf(tau_front_r, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);
    tau_rear_r = clampf(tau_rear_r, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);
    tau_front_l = clampf(tau_front_l, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);
    tau_rear_l = clampf(tau_rear_l, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);

    /* 过死点/关节硬限位保护 (所有输出路径共用):
     * 机构翻过死点后, 拟合出的腿长/摆角不再随关节角变化, 控制看不出误差会
     * 持续给力矩, 关节就被驱动着转圈 (实测右髋转过 421mm/−74° 后一直转)。
     * 这里按关节本身兜底:
     *   1) 关节角相对标定零点超 ±3.0rad -> 该腿力矩清零;
     *   2) 关节角速率 >8rad/s 但腿长/摆角速率都很小 -> 判定过死点, 清零。
     * 正常运动实测 |delta|可达 2.52rad (140mm/+15°), 关节速率峰值约 2~3rad/s。 */
    {
        float qref[4];
        int s;
        JointCalibration_GetActiveRef(qref);
        for (s = 0; s < CHASSIS_LEG_NUM; s++)
        {
            const LegState_t *lg = &joints->leg[s];
            int f = (s == LEG_SIDE_RIGHT) ? 0 : 2;
            int r = f + 1;
            int bad = 0;
            float *tf = (s == LEG_SIDE_RIGHT) ? &tau_front_r : &tau_front_l;
            float *tr = (s == LEG_SIDE_RIGHT) ? &tau_rear_r : &tau_rear_l;

            if ((!rotary && fabsf(joints->q_active[f] - qref[f]) > 3.0f) ||
                fabsf(joints->q_active[r] - qref[r]) > 3.0f)
                bad = 1;
            if (rotary && (!lg->valid || !isfinite(joints->q_active[f]) ||
                !isfinite(joints->q_active[r]) || joints->q_active[r] < 0.85f ||
                joints->q_active[r] > 2.65f || !isfinite(lg->length) ||
                lg->length < 0.075f || lg->length > LEG_KIN_LEN_MAX + 0.080f))
                bad = 1;
            if ((fabsf(joints->q_rate_active[f]) > 8.0f ||
                 fabsf(joints->q_rate_active[r]) > 8.0f) &&
                fabsf(lg->length_dot) < 0.05f && fabsf(lg->swing_dot) < 0.3f)
                bad = 1;
            if (bad)
            {
                *tf = 0.0f;
                *tr = 0.0f;
            }
        }
    }

    /* 当前采用的 MJCF 主动关节顺序 [thigh_R, rocker_R1_joint, thigh_L, rocker_L1_joint ] */
    tau_active[0] = tau_front_r;
    tau_active[1] = tau_rear_r;
    tau_active[2] = tau_front_l;
    tau_active[3] = tau_rear_l;

    /* 主动关节 -> 电机力矩, 输出 ID 顺序 [ID1, ID2, ID3, ID4] */
    JointCalibration_ActiveToMotorForce(tau_active, tau_id);

    for (i = 0; i < 4; i++)
    {
        DMMotorInstance *motor = legs[i];
        if (motor == 0)
            continue;
        /* 力矩直通: 内/外环全部 OPEN */
        motor->motor_settings.outer_loop_type = OPEN_LOOP;
        motor->motor_settings.close_loop_type = OPEN_LOOP;
        DMMotorSetRef(motor, clampf(tau_id[i], -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX));
        DMMotorEnable(motor);
    }

    for (i = 0; i < CHASSIS_WHEEL_NUM; i++)
    {
        /* 正的虚拟轮矩 = 前进。 */
        float sign = (i == 0) ? WHEEL_DIR_SIGN_LEFT : WHEEL_DIR_SIGN_RIGHT;
        if (wheels[i] != 0)
            DJIMotorSetTorque(wheels[i], u->wheel_torque[i] * sign);
    }
    return 0;
}

int OutputMap_Apply(const JointState_t *joints, const LegLengthCtrl_t *leg_ctrl,
                    const ChassisVirtualInput_t *u, DJIMotorInstance *wheels[CHASSIS_WHEEL_NUM],
                    DMMotorInstance *legs[4], uint8_t enable)
{
    return output_apply(joints, leg_ctrl, u, wheels, legs, enable, 0U);
}

int OutputMap_ApplyRotary(const JointState_t *joints, const LegLengthCtrl_t *leg_ctrl,
                          const ChassisVirtualInput_t *u, DJIMotorInstance *wheels[CHASSIS_WHEEL_NUM],
                          DMMotorInstance *legs[4], uint8_t enable)
{
    return output_apply(joints, leg_ctrl, u, wheels, legs, enable, 1U);
}
