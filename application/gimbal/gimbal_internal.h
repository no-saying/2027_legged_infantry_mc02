/**
 * @file gimbal_internal.h
 * @brief 云台全局上下文: 电机、通信、IMU 与状态/参考/基座姿态/力矩指令/保护
 *
 * 与底盘 application/chassis/common/chassis_internal.h 的 Chassis_t 对齐:
 * 只有 GimbalInit() 写指针/通信实例, GimbalTask() 每拍读写其余字段。
 * 本文件只允许 application/gimbal 内部模块包含; 对外接口仍走 gimbal.h。
 */
#ifndef GIMBAL_INTERNAL_H
#define GIMBAL_INTERNAL_H

#include "gimbal_def.h"
#include "gimbal_config.h"
#include "robot_def.h"
#include "dmmotor.h"
#include "message_center.h"

typedef struct
{
    /* 电机 */
    DMMotorInstance *yaw_motor;
    DMMotorInstance *pitch_motor;

    /* 通信: gimbal_cmd/gimbal_feed/chassis_feed */
    Publisher_t *gimbal_pub;
    Subscriber_t *gimbal_sub;
    Subscriber_t *chassis_feed_sub;
    Gimbal_Ctrl_Cmd_s cmd_recv;        /* 来自 robot_cmd 的控制信息 */
    Gimbal_Upload_Data_s feedback_data; /* 回传给 robot_cmd 的云台状态 */
    Chassis_Upload_Data_s chassis_fetch_data; /* 底盘反馈信息 */

    /* IMU 与运行中间量 */
    attitude_t *imu_data;              /* INS 姿态结果 (全局实例指针) */
    float speed_forward;               /* pitch 速度前馈 */
    float rotate_compensator;          /* yaw 旋转补偿 (预留) */

    /* 状态与参考 (LQR/估计/力控框架预留) */
    GimbalState_t state;               /* 关节空间状态 */
    GimbalReference_t ref;             /* 当前参考 */
    GimbalBaseAttitude_t base;         /* 基座姿态四元数 q + pitch_dot (0x311) */

    /* 力矩指令 */
    GimbalTorqueCmd_t torque_cmd;      /* 控制律输出 (N·m) */
    GimbalTorqueCmd_t torque_out;      /* 限幅后实际输出 (N·m) */

    /* 模式与保护 */
    gimbal_mode_e mode;                /* 当前控制模式 */
    uint32_t cmd_last_ms;              /* 上位机最近收到时间 (失联判定) */
    uint32_t chassis_last_ms;          /* 底盘反馈最近收到时间 */
    uint8_t ref_valid;                 /* 参考有效 */
    uint8_t guard_estop;               /* 安全急停锁存 */

    /* 底盘 Recovery 保持 (不用 IMU): 进入时锁存的目标电机角 */
    uint8_t recovery_hold_valid;
    float recovery_pitch_target_rad;
    /* yaw 对准: 连续相对角、候选目标 (0/+π/-π)、堵转换向重试 */
    float recovery_yaw_total0;
    float recovery_yaw_rel0;
    float recovery_yaw_target_rel;
    float recovery_yaw_candidates[3];
    uint8_t recovery_yaw_candidate;
    uint8_t recovery_yaw_reached; /* 已到位: 锁存后不再因堵转切目标 */
    float recovery_yaw_stall_s;
    uint32_t recovery_last_ms;
} Gimbal_t;

/* 兼容早期骨架头文件中使用的类型名 */
typedef Gimbal_t GimbalContext;

#endif /* GIMBAL_INTERNAL_H */
