/**
 * @file leg_kinematics.h
 * @brief 串联腿虚拟坐标运动学: 主动关节角 <-> (虚拟腿长 l, 摆角 theta)
 *
 * 方法来自 ZZU_LEG_CODE leg_kin_v3 的二维三次多项式形式, 但系数由
 * tools/chassis_model/generate_model.py 从当前 MJCF 按**物理左右分别**重新拟合。
 * 原因:
 *   - ZZU 原 cal_l/cal_sw 的零点/坐标基准与当前 MJCF 不一致;
 *   - MJCF L/R 与实物相反, 且 CAD 两侧主动关节零点不对称, 不能用镜像近似。
 *
 * 拟合范围 = l ∈ [0.125, 0.330] m；运行时 2D 五次拟合误差
 *   l < 0.13 mm, theta < 0.0004 rad (当前 MJCF 采样点最大误差)。
 *
 * 输入关节角约定: 实测标定后的 MJCF 主动关节角(见 joint_calibration)。
 * 摆角 theta 约定(PDF 8.1):
 *   theta = 0  虚拟腿竖直, 轮心在髋正下方
 *   theta > 0  腿向后摆(髋相对轮心前移)
 *   theta < 0  腿向前摆(髋相对轮心后移)
 *
 * 物理侧 / 电机:
 *   右: MJCF L, RF(ID2) front + RR(ID4) rear
 *   左: MJCF R, LF(ID1) front + LR(ID3) rear
 */
#ifndef CHASSIS_LEG_KINEMATICS_H
#define CHASSIS_LEG_KINEMATICS_H

#include "chassis_def.h"

typedef enum
{
    LEG_SIDE_LEFT = 0,   /* 物理左: MJCF R, 电机 LF(ID1)/LR(ID3) */
    LEG_SIDE_RIGHT = 1,  /* 物理右: MJCF L, 电机 RF(ID2)/RR(ID4) */
} LegSide_e;

#define LEG_KIN_LEN_MIN 0.125f
#define LEG_KIN_LEN_MAX 0.330f

typedef struct
{
    float length;          /* l, m */
    float swing;           /* theta, rad */
    float jacobian[2][2];  /* d(l,theta)/d(front,rear) */
} LegVirtual_t;

void LegKinematics_Init(void);

/** @brief 正解: 该侧主动关节角 -> (l, theta) + 雅可比 */
void LegKinematics_Forward(LegSide_e side, float front, float rear,
                           LegVirtual_t *out);

/** @brief 逆解: (l, theta) -> 该侧主动关节角 (名义点线性初值 + 牛顿迭代) */
void LegKinematics_Inverse(LegSide_e side, float length, float swing,
                           float *front, float *rear);

/** @brief 关节速度 -> l_dot, theta_dot */
void LegKinematics_Velocity(LegSide_e side, float front, float rear,
                            float front_vel, float rear_vel,
                            float *length_dot, float *swing_dot);

/** @brief 关节力矩 -> 虚拟广义力 (F_l, M_theta) */
void LegKinematics_JointToVirtual(LegSide_e side, float front, float rear,
                                  float tau_front, float tau_rear,
                                  float *force_l, float *moment_theta);

/** @brief 虚拟广义力 -> 关节力矩 (J^T) */
void LegKinematics_VirtualToJoint(LegSide_e side, float front, float rear,
                                  float force_l, float moment_theta,
                                  float *tau_front, float *tau_rear);

/** @brief 虚拟广义力 -> 关节力矩 (三角解耦)
 *
 * 机构雅可比是上三角: ∂l/∂q_front ≈ 0, 前关节是**纯摆角执行器**,
 * 后关节才改腿长 (∂l/∂q_rear) 但同时强耦合摆角 (∂θ/∂q_rear ≈ 0.84)。
 * 用 J^T 映射时, 摆矩 M 会以 0.84·M 打进后关节, 把腿长打飞、机构折叠。
 * 这里改成:
 *   τ_front = ∂θ/∂q_front · M     (摆角只走前关节, 不影响腿长)
 *   τ_rear  = ∂l/∂q_rear  · F_l   (腿长只走后关节)
 * 摆角控制由此与腿长彻底解耦, 折叠/左右分叉消失。 */
void LegKinematics_VirtualToJointDecoupled(LegSide_e side, float front, float rear,
                                           float force_l, float moment_theta,
                                           float *tau_front, float *tau_rear);

#endif /* CHASSIS_LEG_KINEMATICS_H */
