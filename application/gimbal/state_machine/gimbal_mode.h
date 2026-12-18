/**
 * @file gimbal_mode.h
 * @brief 云台模式切换 (同底盘 work_mode): 零力/陀螺/自由/导航/调试
 *
 * 统一内环只在 GYRO(陀螺)模式使能; 零力=停, 自由/调试保留作 A/B 对比.
 */
#ifndef GIMBAL_MODE_H
#define GIMBAL_MODE_H

#include "gimbal_internal.h"

void GimbalMode_Init(void);

/**
 * @brief 模式切换: 使能/停止电机, 决定是否跑 LQR+力控内环
 */
void GimbalMode_Update(GimbalContext *ctx);

#endif /* GIMBAL_MODE_H */
