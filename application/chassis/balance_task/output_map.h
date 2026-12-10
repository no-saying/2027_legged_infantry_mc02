/**
 * @file output_map.h
 * @brief 虚拟输入 -> 执行器: 轮力矩 + 关节力矩
 *
 * U = [T_wl, T_wr, T_bl, T_br] (输出轴 N·m)
 * 关节: 腿长 PID 的 F_l + LQR 的 M_theta -> J^T -> 主动关节力矩 -> A^T -> 电机力矩
 */
#ifndef CHASSIS_OUTPUT_MAP_H
#define CHASSIS_OUTPUT_MAP_H

#include "chassis_def.h"
#include "joint_state.h"
#include "leg_length_ctrl.h"
#include "dji_motor.h"
#include "dmmotor.h"

void OutputMap_Init(void);

/**
 * @return 0 已输出, -1 参数非法/未使能
 */
int OutputMap_Apply(const JointState_t *joints, const LegLengthCtrl_t *leg_ctrl,
                    const ChassisVirtualInput_t *u,
                    DJIMotorInstance *wheels[CHASSIS_WHEEL_NUM],
                    DMMotorInstance *legs[4], uint8_t enable);

/* Experimental recovery-only mapping for continuously tracked front joints. */
int OutputMap_ApplyRotary(const JointState_t *joints, const LegLengthCtrl_t *leg_ctrl,
                          const ChassisVirtualInput_t *u,
                          DJIMotorInstance *wheels[CHASSIS_WHEEL_NUM],
                          DMMotorInstance *legs[4], uint8_t enable);

#endif /* CHASSIS_OUTPUT_MAP_H */
