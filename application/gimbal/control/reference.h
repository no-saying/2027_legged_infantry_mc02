/**
 * @file reference.h
 * @brief 云台参考生成 (同底盘 reference): 自瞄轨迹 / 遥控角度 → GimbalReference_t
 *
 * 自瞄给全轨迹 (θ,θ̇,θ̈), 遥控给目标角 (vel=acc=0). 之后走同一内环.
 */
#ifndef GIMBAL_REFERENCE_H
#define GIMBAL_REFERENCE_H

#include "gimbal_def.h"

/* 自瞄(上位机规划): 绝对值轨迹 */
void GimbalReference_FromPlanner(float yaw, float yaw_vel, float yaw_acc,
                                 float pitch, float pitch_vel, float pitch_acc,
                                 GimbalReference_t *ref);

/* 遥控: 目标角镇定 */
void GimbalReference_FromRemote(float yaw, float pitch, GimbalReference_t *ref);

#endif /* GIMBAL_REFERENCE_H */
