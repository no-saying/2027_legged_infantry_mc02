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

int OutputMap_Apply(const JointState_t *joints, const LegLengthCtrl_t *leg_ctrl,
                    const ChassisVirtualInput_t *u,
                    DJIMotorInstance *wheels[CHASSIS_WHEEL_NUM],
                    DMMotorInstance *legs[4], uint8_t enable)
{
    float tau_front_l, tau_rear_l, tau_front_r, tau_rear_r;
    float tau_active[4], tau_id[4];
    int i;

    if (!enable || joints == 0 || leg_ctrl == 0 || u == 0 ||
        wheels == 0 || legs == 0)
        return -1;

    /* 物理右: active[0]=thigh_L, active[1]=rocker_L1 */
    LegKinematics_VirtualToJoint(LEG_SIDE_RIGHT,
                                 joints->q_active[0], joints->q_active[1],
                                 leg_ctrl->force[LEG_SIDE_RIGHT],
                                 u->leg_torque[LEG_SIDE_RIGHT],
                                 &tau_front_r, &tau_rear_r);
    /* 物理左: active[2]=thigh_R, active[3]=rocker_R1 */
    LegKinematics_VirtualToJoint(LEG_SIDE_LEFT,
                                 joints->q_active[2], joints->q_active[3],
                                 leg_ctrl->force[LEG_SIDE_LEFT],
                                 u->leg_torque[LEG_SIDE_LEFT],
                                 &tau_front_l, &tau_rear_l);

    tau_front_r = clampf(tau_front_r, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);
    tau_rear_r = clampf(tau_rear_r, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);
    tau_front_l = clampf(tau_front_l, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);
    tau_rear_l = clampf(tau_rear_l, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);

    /* 主动关节顺序 [thigh_L, rocker_L1, thigh_R, rocker_R1] */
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
