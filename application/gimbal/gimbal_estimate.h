/**
 * @file gimbal_estimate.h
 * @brief 云台估计编排: joint_state + base_attitude → state/base (同底盘 chassis_estimate)
 */
#ifndef GIMBAL_ESTIMATE_H
#define GIMBAL_ESTIMATE_H

#include "gimbal_internal.h"

void GimbalEstimate_Init(void);

/**
 * @brief 每拍更新 ctx->state (关节角/角速度) 与 ctx->base (基座姿态)
 */
void GimbalEstimate_Update(GimbalContext *ctx);

#endif /* GIMBAL_ESTIMATE_H */
