/**
 * @file gimbal_comm.h
 * @brief 云台通信: 上位机轨迹收 / 云台反馈发 / 底盘 0x311 基座姿态收
 */
#ifndef GIMBAL_COMM_H
#define GIMBAL_COMM_H

#include "gimbal_def.h"
#include <stdint.h>

void GimbalComm_Init(void);

/**
 * @brief 取上位机自瞄轨迹 (绝对值: yaw/yaw_vel/yaw_acc/pitch/...) 与模式
 * @return 1=有新数据 0=无
 */
uint8_t GimbalComm_GetPlanner(float *yaw, float *yaw_vel, float *yaw_acc,
                              float *pitch, float *pitch_vel, float *pitch_acc,
                              uint8_t *mode);

/**
 * @brief 回传云台状态给上位机 (自瞄/调式)
 */
void GimbalComm_SendFeedback(const GimbalState_t *s, float bullet_speed,
                             uint16_t bullet_count);

/**
 * @brief 取基座姿态 (四元数 q + pitch_dot). q 由云台 IMU 四元数 + 编码器反解,
 *        pitch_dot 来自 0x311; 供 IK 与重力前馈.
 */
void GimbalComm_GetBaseAttitude(GimbalBaseAttitude_t *base);

#endif /* GIMBAL_COMM_H */
