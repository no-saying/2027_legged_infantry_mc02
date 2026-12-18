/**
 * @file base_attitude.h
 * @brief 基座姿态估计: 四元数 (云台 IMU 四元数 + 编码器反解 q_base, 无欧拉角)
 *        + pitch_dot (0x311 pitch_rate_mrads, 抬头为正).
 */
#ifndef GIMBAL_BASE_ATTITUDE_H
#define GIMBAL_BASE_ATTITUDE_H

#include "gimbal_def.h"

void GimbalBaseAttitude_Init(void);

/**
 * @brief 更新基座姿态四元数 q_base (wxyz, body->world) 与 pitch_dot.
 *        q_base = q_gimbal ⊗ conj(q_gimbal_base), q_gimbal_base 由编码器 yaw/pitch 构造.
 *        pitch/roll/yaw 字段由 q 反算, 仅供显示/调试, 控制计算只用 q.
 */
void GimbalBaseAttitude_Update(GimbalBaseAttitude_t *base);

#endif /* GIMBAL_BASE_ATTITUDE_H */
