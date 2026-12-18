/**
 * @file gimbal_guard.h
 * @brief 云台安全保护 (同底盘 chassis_guard): 限位/超力矩/失联超时/急停
 */
#ifndef GIMBAL_GUARD_H
#define GIMBAL_GUARD_H

#include "gimbal_internal.h"

void GimbalGuard_Init(void);

/**
 * @brief 安全巡检: 更新 ctx->guard_estop (1=触发急停)
 *   - pitch 越限
 *   - 力矩超限
 *   - 上位机/底盘失联超时
 */
void GimbalGuard_Check(GimbalContext *ctx);

#endif /* GIMBAL_GUARD_H */
