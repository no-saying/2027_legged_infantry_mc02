/**
 * @file joint_state.h
 * @brief DM4310 编码器 → 云台关节角/角速度 (同底盘 joint_state)
 */
#ifndef GIMBAL_JOINT_STATE_H
#define GIMBAL_JOINT_STATE_H

#include "gimbal_def.h"
#include "dmmotor.h"

void GimbalJointState_Init(void);

/**
 * @brief 从 yaw/pitch 电机编码器更新关节空间状态
 */
void GimbalJointState_Update(DMMotorInstance *yaw, DMMotorInstance *pitch,
                             GimbalState_t *s);

#endif /* GIMBAL_JOINT_STATE_H */
