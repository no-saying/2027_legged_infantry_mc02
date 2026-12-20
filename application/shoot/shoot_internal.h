/**
 * @file shoot_internal.h
 * @brief 发射全局上下文: 摩擦轮/拨盘电机、通信命令与反馈
 *
 * 与底盘 Chassis_t / 云台 Gimbal_t 对齐:
 * 只有 ShootInit() 写指针/通信实例, ShootTask() 每拍读写其余字段。
 * 本文件只允许 application/shoot 内部模块包含; 对外接口仍走 shoot.h。
 */
#ifndef SHOOT_INTERNAL_H
#define SHOOT_INTERNAL_H

#include "robot_def.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "message_center.h"

typedef struct
{
    /* 电机: 摩擦轮 [左, 右] 与拨盘 */
    DJIMotorInstance *friction_l;
    DJIMotorInstance *friction_r;
    DMMotorInstance *loader;

    /* 通信 */
    Publisher_t *shoot_pub;
    Subscriber_t *shoot_sub;
    Subscriber_t *chassis_feed_sub;
    Shoot_Ctrl_Cmd_s cmd_recv;          /* 来自 robot_cmd 的控制信息 */
    Shoot_Upload_Data_s feedback_data;  /* 回传给 robot_cmd 的发射状态 */
    Chassis_Upload_Data_s chassis_fetch_data; /* 底盘反馈信息 */

    /* 摩擦轮运行状态 (指令开启或仍惯性旋转), 供 INS 加速度滤波门控 */
    volatile uint8_t friction_active_flag;
} Shoot_t;

#endif /* SHOOT_INTERNAL_H */
