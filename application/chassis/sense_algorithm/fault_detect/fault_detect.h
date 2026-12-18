/**
 * @file fault_detect.h
 * @brief 异常分级 (PDF 11.2), 200 Hz 调用
 */
#ifndef CHASSIS_FAULT_DETECT_H
#define CHASSIS_FAULT_DETECT_H

#include "chassis_def.h"
#include "joint_state.h"
#include "imu_attitude.h"

typedef struct
{
    float c1;   /* 一般异常计数 */
    float c2;   /* 严重异常计数 */
    float c_ot; /* 翻倒计数 */
    uint8_t initialized;
} FaultDetect_t;

void FaultDetect_Init(FaultDetect_t *fd);
void FaultDetect_Reset(FaultDetect_t *fd);

void FaultDetect_Update(FaultDetect_t *fd, const ChassisState_t *state,
                        const JointState_t *joints, const IMUState_t *imu,
                        const ChassisVirtualInput_t *u,
                        uint8_t mode, float dt, ChassisDetect_t *detect);

#endif /* CHASSIS_FAULT_DETECT_H */
