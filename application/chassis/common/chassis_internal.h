/**
 * @file chassis_internal.h
 * @brief 底盘应用内部上下文 (chassis.c 与 chassis_* 流水线模块共享)
 *
 * 只允许 application/chassis 内部模块包含; 对外接口仍走 chassis.h。
 */
#ifndef CHASSIS_INTERNAL_H
#define CHASSIS_INTERNAL_H

#include "chassis.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "mtf01.h"
#include "message_center.h"
#include "power_switch.h"
#include "referee_task.h"
#include "ins_task.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"
#include "buzzer.h"
#include "CAN_supercap_communication.h"
#include "chassis_power_control.h"

#include "sensor_snapshot.h"
#include "wheel_odometry.h"
#include "chassis_estimator.h"
#include "contact_detect.h"
#include "fault_detect.h"
#include "step_detect.h"
#include "jump_window.h"
#include "cross_bank.h"
#include "fsm_core.h"
#include "balance_control.h"
#include "leg_length_ctrl.h"
#include "standup_handover.h"
#include "leg_kinematics.h"
#include "leg_geometry.h"
#include "output_map.h"
#include "model_generated.h"
#include "lqr_gain.h"

#include <math.h>
#include <string.h>

/* 底盘全局上下文: 电机实例、通信命令/反馈、估计层与控制层状态。
 * 只有 ChassisInit() 写指针类成员, 其余每拍读写。 */
typedef struct
{
    /* 电机 */
    DJIMotorInstance *wheel_motors[HUBS_NUMBER]; /* 0-左, 1-右 */
    DMMotorInstance *leg_motors[4];              /* ID1..ID4 */

    /* 命令与反馈 */
    Chassis_Ctrl_Cmd_s cmd;            /* 合并后的底盘控制命令 (vx/vy/wz 等) */
    Chassis_Power_Data_s power_cmd;    /* 功率限制给定, 来自超级电容/功率控制 */
    Chassis_Upload_Data_s feedback;    /* 上传给云台板/下位机的底盘反馈 */
    Gimbal_Upload_Data_s gimbal_feedback; /* 云台反馈 (yaw 跟随用) */
    chassis_mode_leg leg_mode;         /* 腿模式命令 (来自 cmd_4) */
    chassis_peek_mode peek_mode;       /* 峰值模式命令 (来自 cmd_3) */
    uint8_t supercap_enable;           /* 超级电容使能 (来自 cmd_3) */
    uint8_t switch_enable;             /* 腿部电源开关 (来自 cmd_4) */
    uint8_t feedback_time;             /* 旧版反馈分频, 当前无引用 */
    float hang_height;                 /* 悬挂/抬升模式设定高度 (m, 来自 cmd_4) */
    uint32_t cmd_last_ms;              /* 最近一次收到模式包 (0x314) 的时间 */
    uint32_t motion_last_ms;           /* 最近一次收到运动包 (0x312) 的时间 */
    uint8_t mode_rx_seen;              /* 收到过 0x313 模式包 (用于超时判断) */
    uint8_t gimbal_yaw_aligned;        /* 0x313 HEADING.flags: 云台 YawFront 已对齐 */

    attitude_t *imu_data;              /* INS 姿态结果 (全局实例指针) */
    referee_info_t *referee;           /* 裁判系统原始数据 */
    Referee_Interactive_info_t ui_data; /* 裁判系统 UI 绘制缓存 */
    SuperCap_s *supercap;              /* 超级电容实例 */
    BuzzzerInstance *buzzer;           /* 蜂鸣器实例 */

#ifdef CHASSIS_BOARD
    Subscriber_t *sub_cmd;             /* 底盘命令订阅者 */
    Subscriber_t *sub_power;           /* 功率命令订阅者 */
    Publisher_t *pub;                  /* 底盘反馈发布者 */
    MTF01_Recv_s *mtf01;               /* MTF01 测距/光流 */
    CANCommInstance *can_comm[3];      /* 与云台板通信: 0=运动 1=航向 2=辅助 */
    Chassis_Ctrl_Motion_s cmd_motion;  /* 0x312 运动指令缓存 */
    Chassis_Ctrl_Heading_s cmd_heading;/* 0x313 航向/模式缓存 */
    Chassis_Ctrl_Aux_s cmd_aux;        /* 0x314 辅助设置缓存 */
#endif
    /* 估计/检测/状态机 */
    SensorRaw_t raw;               /* 每拍传感器快照 (IMU/轮速/关节) */
    ChassisEstimator_t estimator;  /* 估计层: 关节/里程计/支撑力/状态 */
    ContactDetect_t contact;       /* 触地检测 (200 Hz) */
    FaultDetect_t fault;           /* 故障检测与锁存 (DM 离线/关节越界等) */
    StepDetect_t step;             /* 台阶检测 */
    JumpWindow_t jump;             /* 起跳窗口 */
    CrossBank_t bank;              /* 过坎检测 */
    FsmCore_t fsm;                 /* 顶层状态机 (INIT/MATURE/DEAD...) */
    ChassisCtx_t ctx;              /* 控制上下文: state/ref/detect/mode */
    ChassisDetect_t detect;        /* 检测结果汇总 (承重/腾空/故障) */
    BalanceControl_t balance;      /* LQR 平衡控制器 (含积分/调度 K) */
    LegLengthCtrl_t leg_ctrl;      /* 腿长环 (轴向力/前馈/阻尼) */
    ChassisVirtualInput_t virtual_input; /* 虚拟输入 [TwL,TwR,M_L,M_R] */
    uint8_t control_ready;         /* 控制层就绪 (由 CHASSIS_CONTROL_ENABLE 决定) */

    /* 保护状态 (chassis_guard.c) */
    uint8_t swing_recover;         /* 大摆角/过死点: 摆角回中模式 */
} Chassis_t;

#endif /* CHASSIS_INTERNAL_H */
