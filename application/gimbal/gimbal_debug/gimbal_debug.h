/**
 * @file gimbal_debug.h
 * @brief 云台 USB 调试/录波 (同 chassis_debug)
 */
#ifndef GIMBAL_DEBUG_H
#define GIMBAL_DEBUG_H

#include "gimbal_internal.h"

void GimbalDebug_Init(void);
void GimbalDebug_Task(void);

#endif /* GIMBAL_DEBUG_H */
