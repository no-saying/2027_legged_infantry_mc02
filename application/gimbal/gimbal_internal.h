/**
 * @file gimbal_internal.h
 * @brief 云台全局上下文: 电机、状态、参考、基座姿态、力矩指令与保护
 */
#ifndef GIMBAL_INTERNAL_H
#define GIMBAL_INTERNAL_H

#include "gimbal_def.h"
#include "gimbal_config.h"
#include "robot_def.h"
#include "dmmotor.h"

typedef struct
{
    /* 电机 */
    DMMotorInstance *yaw_motor;
    DMMotorInstance *pitch_motor;

    /* 状态与参考 */
    GimbalState_t state;          /* 关节空间状态 */
    GimbalReference_t ref;        /* 当前参考 */
    GimbalBaseAttitude_t base;    /* 基座姿态四元数 q(虚拟基座 IMU) + pitch_dot (0x311) */

    /* 力矩指令 */
    GimbalTorqueCmd_t torque_cmd; /* 控制律输出 (N·m) */
    GimbalTorqueCmd_t torque_out; /* 限幅后实际输出 (N·m) */

    /* 模式与保护 */
    gimbal_mode_e mode;           /* 当前控制模式 */
    uint32_t cmd_last_ms;         /* 上位机最近收到时间 (失联判定) */
    uint32_t chassis_last_ms;     /* 底盘反馈最近收到时间 */
    uint8_t ref_valid;            /* 参考有效 */
    uint8_t guard_estop;          /* 安全急停锁存 */
} GimbalContext;

#endif /* GIMBAL_INTERNAL_H */
