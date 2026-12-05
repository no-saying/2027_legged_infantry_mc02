/**
 * @file joint_calibration.h
 * @brief DM 电机编码器 <-> MJCF/CAD 主动关节角 的零点/耦合标定
 *
 * 标定依据(2026-12-02, 用户实测):
 *   实物姿态 = MuJoCo 第三张图: 虚拟腿 l = 0.330 m, theta = -90 deg
 *   (theta 约定: 竖直为 0, 腿向后/髋前移为正; 所以 -90 deg = 腿水平向前)
 *
 * 电机 ID 顺序(物理):
 *   ID1 = 左前(LF) front, ID2 = 右前(RF) front,
 *   ID3 = 左后(LR) rear,  ID4 = 右后(RR) rear
 *
 * 主动关节顺序(MJCF/ZZU):
 *   [thigh_L, rocker_L1, thigh_R, rocker_R1]
 *   = [RF front, RF rear, LF front, LF rear]
 *   = [ID2, ID4, ID1, ID3]
 *
 * 映射关系(ZZU motor_to_active_position):
 *   q = q_ref + A * (e_motor_order - e_ref_motor_order)
 *   其中 e_motor_order = [ID2, ID4, ID1, ID3]
 *
 * 运动学多项式已按正常运动范围 0.167~0.330 m 双侧重拟合, q_ref 的
 * l=0.330 m / theta=-90deg 在拟合范围内(误差 < 0.2 mm / 0.02deg)。
 */
#ifndef CHASSIS_JOINT_CALIBRATION_H
#define CHASSIS_JOINT_CALIBRATION_H

#include "chassis_def.h"
#include "leg_kinematics.h"

/* 输入 e 为 DM 原始编码器角, 顺序 [ID1, ID2, ID3, ID4] */
void JointCalibration_Init(void);

/**
 * @brief 编码器 -> 主动关节角
 * @param e_id       [ID1, ID2, ID3, ID4] 原始编码器角 (rad)
 * @param q_active   [thigh_L, rocker_L1, thigh_R, rocker_R1] (rad)
 */
void JointCalibration_MotorToActive(const float e_id[4], float q_active[4]);

/**
 * @brief 主动关节角 -> 编码器
 */
void JointCalibration_ActiveToMotor(const float q_active[4], float e_id[4]);

/**
 * @brief 编码器速度 -> 主动关节角速度 (同一 A 矩阵)
 */
void JointCalibration_MotorToActiveRate(const float e_rate_id[4], float q_rate_active[4]);

/**
 * @brief 电机力矩 -> 主动关节力矩 (A^-T)
 */
void JointCalibration_MotorToActiveForce(const float tau_motor_id[4], float tau_active[4]);

/**
 * @brief 主动关节力矩 -> 电机力矩 (A^T), 输出 ID 顺序 [ID1..ID4]
 */
void JointCalibration_ActiveToMotorForce(const float tau_active[4], float tau_motor_id[4]);

/**
 * @brief 取某一物理侧的前/后关节角, 直接送 LegKinematics_Forward
 */
void JointCalibration_GetLegJoints(const float e_id[4], LegSide_e side,
                                   float *front, float *rear);

/**
 * @brief 取标定参考姿态的主动关节角 [thigh_L, rocker_L1, thigh_R, rocker_R1]
 *        供输出层做过死点/关节硬限位判断。
 */
void JointCalibration_GetActiveRef(float q_ref[4]);

#endif /* CHASSIS_JOINT_CALIBRATION_H */
