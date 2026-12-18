/**
 * @file gravity_ff.h
 * @brief 云台重力矩前馈 (同底盘 leg_gravity_ff)
 *
 * 用云台 IMU 四元数 q[4] (w,x,y,z, body->world, 即 INS_GetQuaternion()):
 *   g_b = R(q)^T · [0, 0, -g]^T      (世界重力转到云台机体系)
 * 再对关节轴取矩, 不用欧拉角, 避免万向锁.
 * 云台与底盘在 roll 方向无相对运动, 云台 IMU 姿态的 roll 即基座 roll.
 * 简化质心 (相机 X 臂长 l):
 *   pitch 轴 (机体系 Y 轴): G_pitch = (r_com × m*g_b)·ŷ = -m*g*l*g_b[2]
 *   yaw 轴: (r_com × m*g_b)·轴_yaw_in_body, 基座水平时≈0
 */
#ifndef GIMBAL_GRAVITY_FF_H
#define GIMBAL_GRAVITY_FF_H

#include "gimbal_def.h"

/* q_wxyz: 云台 IMU 世界姿态四元数 (body→world, INS_GetQuaternion()) */
/* pitch 轴重力矩 (N·m) */
float GimbalGravityFF_Pitch(const float q_wxyz[4]);

/* yaw 轴重力矩 (N·m), 需关节 pitch 确定 yaw 轴在机体系中的方向 */
float GimbalGravityFF_Yaw(const float q_wxyz[4], const GimbalState_t *s);

#endif /* GIMBAL_GRAVITY_FF_H */
