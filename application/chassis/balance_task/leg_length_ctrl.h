/**
 * @file leg_length_ctrl.h
 * @brief 腿长 PID + 重力前馈, 输出虚拟腿力 F_l (N)
 */
#ifndef CHASSIS_LEG_LENGTH_CTRL_H
#define CHASSIS_LEG_LENGTH_CTRL_H

#include "chassis_def.h"
#include "joint_state.h"
#include "controller.h"

typedef struct
{
    PIDInstance pid[CHASSIS_LEG_NUM];
    float force[CHASSIS_LEG_NUM];
    float gravity_scale; /* 1=正常落地支撑; 0=架空测试(无体重压在腿上) */
} LegLengthCtrl_t;

void LegLengthCtrl_Init(LegLengthCtrl_t *ll);
float LegLengthCtrl_Update(LegLengthCtrl_t *ll, int side,
                           const LegState_t *leg, float length_ref, float dt);

#endif /* CHASSIS_LEG_LENGTH_CTRL_H */
