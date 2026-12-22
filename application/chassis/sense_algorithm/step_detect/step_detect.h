/**
 * @file step_detect.h
 * @brief 上台阶检测 (PDF 11.3 + 低姿态抵住立面失速判据), 200 Hz
 */
#ifndef CHASSIS_STEP_DETECT_H
#define CHASSIS_STEP_DETECT_H

#include "chassis_def.h"
#include "joint_state.h"

typedef struct
{
    float timer;
    uint8_t moving;      /* 曾经正常跑到指令速度, 才允许判撞停 */
    uint8_t initialized;
} StepDetect_t;

void StepDetect_Init(StepDetect_t *sd);
void StepDetect_Update(StepDetect_t *sd, const ChassisState_t *state,
                       const JointState_t *joints, float speed_ref,
                       float h_chassis, uint8_t step_allowed, uint8_t mode,
                       float dt, ChassisDetect_t *detect);

#endif /* CHASSIS_STEP_DETECT_H */
