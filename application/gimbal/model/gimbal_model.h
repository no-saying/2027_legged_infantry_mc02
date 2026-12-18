/**
 * @file gimbal_model.h
 * @brief 云台正/逆动力学与运动学 IK
 *
 * 单轴刚体: J·θ̈ + B·θ̇ + G(θ,base) + Fc(θ̇) = τ
 * 正动力学(仿真/辨识校验): θ̈ = (τ − B·θ̇ − G − Fc) / J
 * 逆动力学(计算力矩):      τ = J·θ̈_des + B·θ̇ + G + Fc
 * 重力矩 G 由 control/gravity_ff.c 用云台 IMU 四元数计算 (不用欧拉角, 避免万向锁; 四元数含 roll),
 * 摩擦 Fc 由 lqr_ident_table.c 提供.
 *
 * IK: 基座姿态 + 目标方向(世界系) → 关节角, 抵消基座振荡、解耦 yaw/pitch.
 */
#ifndef GIMBAL_MODEL_H
#define GIMBAL_MODEL_H

#include "gimbal_def.h"

/**
 * @brief 正动力学: 状态+力矩 → 两轴角加速度 (rad/s^2)
 */
void GimbalModel_ForwardDynamics(const GimbalState_t *s,
                                 const GimbalTorqueCmd_t *tau,
                                 const GimbalBaseAttitude_t *base,
                                 float *yaw_ddot, float *pitch_ddot);

/**
 * @brief 逆动力学(线性部分): 状态+期望角加速度 → 力矩 (不含重力/摩擦, 由调用方叠加)
 */
void GimbalModel_InverseDynamicsLinear(const GimbalState_t *s,
                                       float yaw_ddot_des, float pitch_ddot_des,
                                       GimbalTorqueCmd_t *tau);

/**
 * @brief 球面 IK: 目标方向(世界系单位向量) + 基座姿态四元数 → 关节角 (rad)
 *        内部用四元数把世界系目标方向转到基座系: r_b = R(q_base)^T · r_w,
 *        再球面逆解: θ=atan2(-r_z, √(r_x²+r_y²)), ψ=atan2(r_y, r_x). 不用欧拉角.
 * @param q_base_wxyz       基座姿态四元数 w,x,y,z (body->world, 即 GimbalBaseAttitude_t.q)
 * @param target_dir_world  目标视轴方向, 世界系单位向量 (NWU, X 前)
 * @param yaw_ref           输出 yaw 关节角
 * @param pitch_ref         输出 pitch 关节角
 */
void GimbalModel_IK(const float q_base_wxyz[4],
                    const float target_dir_world[3],
                    float *yaw_ref, float *pitch_ref);

#endif /* GIMBAL_MODEL_H */
