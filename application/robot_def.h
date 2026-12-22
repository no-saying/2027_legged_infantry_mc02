/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义!
 * 双板架构: 底盘板 + 云台板 (不再支持单板 ONE_BOARD). */
#define CHASSIS_BOARD //底盘板
//#define GIMBAL_BOARD // 云台板
//ENABLE_ROLL_90_ROTATION
#define VISION_USE_VCP // 使用虚拟串口发送视觉数据
//#define VISION_USE_UART // 使用串口发送视觉数据

/* USB(VCP) 用途三类区分 (master_process.c):
 *   CHASSIS_BOARD : 调试参数记录 (VOFA 遥测 + 台架命令)
 *   GIMBAL_BOARD  : 云台板默认, 与自瞄上位机通信 (VisionToGimbal / GimbalToVision 二进制帧)
 *   调试宏        : 云台板定义 GIMBAL_DEBUG_ENABLE 后, USB 改用于调试参数记录
 *                   (GIM/VIS/GID 文本行 + 角度/GT 直接力矩/USB 目标可绕过遥控离线禁用,
 *                   台架辨识用, 不接自瞄) */
#ifndef GIMBAL_DEBUG_ENABLE
#define GIMBAL_DEBUG_ENABLE 1
#endif

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
/* 云台和底盘指向相同时的 yaw 电机反馈角 (DM4310 输出轴角度, rad).
 * yaw 电机符号约定: 顺时针为负, 逆时针为正.
 * 2026-12-22 重新对正: 当前机械朝前位置 DMMotorGetUnwrappedPosition = -2.889 rad
 * (USB GID 遥测, 60 帧稳定读数). */
#define YAW_CHASSIS_ALIGN_RAD -2.889f
#define YAW_CHASSIS_ALIGN_ECD 6884 // 旧 GM6020 编码器对齐值 (保留兼容, 当前 DM4310 路径不用)
#define YAW_ECD_GREATER_THAN_4096 1 // ALIGN_ECD值是否大于4096,是为1,否为0;用于计算云台偏转角度
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
/* IMU pitch 约定: 低头为正, 抬头为负 -> 允许范围 [-15°, +30°]. */
#define PITCH_MAX_ANGLE 30.0f         // 低头最大 +30°
#define PITCH_MIN_ANGLE -15.0f        // 抬头最小 -15°
// 发射参数
#define ONE_BULLET_DELTA_ANGLE 36    // 发射一发弹丸拨盘转动的距离,由机械设计图纸给出
#define REDUCTION_RATIO_LOADER 49.0f // 拨盘电机的减速比,英雄需要修改为3508的19.0f
#define NUM_PER_CIRCLE 10            // 拨盘一圈的装载量
// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 350              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 300             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 60             // 轮子半径
#define REDUCTION_RATIO_WHEEL 19.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换
#define REAL_WZ_RAT   1000
#define GYRO2GIMBAL_DIR_YAW 1   // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH -1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL -1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反
#define HUBS_NUMBER 2 // 轮子数量: 平衡步兵/两轮差速使用 2 个轮毂


// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD)
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum __attribute__((packed))
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移  //普通模式
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
} chassis_mode_e;
typedef enum
{
    CHASSIS_HANGOFF, //悬挂关闭
    CHASSIS_HANG, // 悬挂开启模式
    CHASSIS_JUMP, // 跳跃模式
}chassis_mode_leg;

typedef enum __attribute__((packed))
{
    peek_none,
    peek_left,
    peek_right,
}chassis_peek_mode;
// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_FREE_MODE,      // 云台自由运动模式,即与底盘分离(底盘此时应为NO_FOLLOW)反馈值为电机total_angle;似乎可以改为全部用IMU数据?
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
    GIMBAL_DEBUG_MODE,
    GIMBAL_NAV_MODE,
    GIMBAL_RECOVERY_MODE   // 底盘 Recovery: 不用 IMU 反馈, yaw 电机编码器保持 0/±180, pitch 保持进入时电机位置
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum __attribute__((packed))
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

/* 弹舱盖枚举保留: 裁判系统交互数据 (modules/referee/rm_referee.h) 仍使用 */
typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;


typedef struct
{ // 功率控制
    float chassis_power_mx;
    float motor_current_up[HUBS_NUMBER]; // 电机电流正上限
    float motor_current_down[HUBS_NUMBER]; // 电机电流负上限
} Chassis_Power_Data_s;

typedef struct
{ // 功率控制
    int8_t motor[4];
} Chassis_Temp_Data_s;
typedef struct 
{
    float spd;
    float dir;
    float tor;
    float speed_pid_out;
    float err;
    float AKp;
    float SKp;
    /* data */
}motor_data;
typedef struct 
{
    motor_data motor[4];
    /* data */ 
} CAP_Ctrl_Chassis_s;

/* 工作模式枚举 (与 chassis_def.h 共用同一套定义, 供云台板/底盘板调试显示) */
#ifndef CHASSIS_WORK_MODE_ENUM_DEFINED
#define CHASSIS_WORK_MODE_ENUM_DEFINED
typedef enum __attribute__((packed))
{
    CHASSIS_WORK_DEPART = 0, /* 底盘航向独立, 绝对航向 */
    CHASSIS_WORK_FOLLOW,     /* 跟随云台 */
    CHASSIS_WORK_GYRO,       /* 小陀螺, 绝对航向 */
} ChassisWorkMode_e;
#endif

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅 (解析后的状态全部使用 enum, Ozone 可直接显示名称)
typedef struct
{
    float vx;            // 前进方向速度 m/s
    float vy;            // 横移方向速度 m/s
    float wz;            // 旋转速度 rad/s
    float offset_angle;  // 底盘和归中位置的夹角 rad
    chassis_mode_e chassis_mode;
    uint16_t chassis_power_limit; // W
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed;
    uint16_t cap_power;
    uint8_t estop;        // 云台板急停位
    uint8_t jump_request; // 手动跳跃请求 (13.8)
    uint8_t jump_enable;  // 跳跃功能开关
    ChassisWorkMode_e work_mode; // 工作模式请求
} Chassis_Ctrl_Cmd_s;


/* ---------------- 上下板 CAN 协议 (双板) ----------------
 * CAN 标准帧 8 字节; 所有包 pack(1) 精确 8 字节, little-endian。
 * 方向: 云台板 -> 底盘板 (命令) / 底盘板 -> 云台板 (反馈)。
 * 详见 doc/上下板CAN协议.md。
 */
#define CHASSIS_CAN_ID_G2C_MOTION   0x312U
#define CHASSIS_CAN_ID_G2C_HEADING  0x313U
#define CHASSIS_CAN_ID_G2C_AUX      0x314U
#define CHASSIS_CAN_ID_C2G_STATE    0x311U
#define CHASSIS_CAN_ID_C2G_LEG      0x315U
#define CHASSIS_CAN_ID_C2G_STATUS   0x316U

/* MOTION.flags */
#define CHASSIS_MOTION_ESTOP       0x01U
#define CHASSIS_MOTION_ZERO_FORCE  0x02U
#define CHASSIS_MOTION_JUMP_REQ    0x04U
#define CHASSIS_MOTION_JUMP_EN     0x08U
/* 遥控 SD 边沿触发的一次性动作请求 (0x312 flags bit4/5) */
#define CHASSIS_MOTION_RECOVERY_REQ 0x10U
#define CHASSIS_MOTION_STEP_REQ     0x20U

/* HEADING.flags */
#define CHASSIS_HEADING_SUPERCAP    0x01U
#define CHASSIS_HEADING_UI_INIT     0x02U
#define CHASSIS_HEADING_LEG_SWITCH  0x04U
#define CHASSIS_HEADING_REVERSE     0x08U
/* 倒地恢复 YawFront: 云台 yaw 已按就近原则转到朝前/朝后 (0° 或 ±180°) */
#define CHASSIS_HEADING_YAW_ALIGNED 0x10U

/* 0x316 STATUS.mode 的 ChassisMode_e 值 (云台板只用到的) */
#define CHASSIS_STATUS_MODE_RECOVERY 3U

/* STATUS.flags */
#define CHASSIS_STATUS_ARMED       0x01U
#define CHASSIS_STATUS_GROUND_L    0x02U
#define CHASSIS_STATUS_GROUND_R    0x04U
#define CHASSIS_STATUS_VALID       0x08U
#define CHASSIS_STATUS_READY       0x10U
#define CHASSIS_STATUS_HANDOVER    0x20U
/* 倒地恢复 YawFront: 底盘请求云台 yaw 就近转到朝前/朝后 */
#define CHASSIS_STATUS_YAW_ALIGN_REQ 0x40U

/* 0x312 云台板->底盘板: 运动指令 (200 Hz) */
typedef struct
{
    int16_t vx_mmps;   /* 前进速度, mm/s (线上沿用云台板遥控符号, 底盘接收后取反) */
    int16_t vy_mmps;   /* 横移速度, mm/s */
    int16_t wz_mrads;  /* 旋转角速度, 0.001 rad/s */
    uint8_t flags;     /* CHASSIS_MOTION_* */
    uint8_t seq;       /* 递增序号, 仅诊断 */
} Chassis_Ctrl_Motion_s;

/* 0x313 云台板->底盘板: 航向基准/工作模式/底盘模式 (100 Hz) */
typedef struct
{
    int16_t yaw_rel_cdeg; /* 云台 yaw 相对角, 0.01 deg (Follow 的航向基准) */
    ChassisWorkMode_e work_mode; /* 0 Depart / 1 Follow / 2 Gyro */
    chassis_mode_e chassis_mode; /* 0..3 */
    uint8_t reserved;     /* 原 leg_mode 槽位, 已废弃, 写 0 */
    uint8_t flags;        /* CHASSIS_HEADING_* */
    uint16_t leg_target_mm; /* 遥控 LS 手动腿长目标 mm, 0 = 不覆盖 */
} Chassis_Ctrl_Heading_s;

/* 0x314 云台板->底盘板: 辅助设置 (50 Hz) */
typedef struct
{
    friction_mode_e friction_mode;
    chassis_peek_mode peek_mode;
    Bullet_Speed_e bullet_speed;
    uint8_t reserved;
    uint16_t power_limit_w; /* W */
    uint16_t hang_height_mm;
} Chassis_Ctrl_Aux_s;

/* ---------------- 底盘板 -> 云台板 反馈 ---------------- */

/* 0x311 STATE (100 Hz): 底盘运动/姿态, 供云台杆臂补偿 */
typedef struct
{
    int16_t vx_mmps;
    int16_t wz_mrads;
    int16_t pitch_cdeg;       /* 0.01 deg, 抬头为正 */
    int16_t pitch_rate_mrads; /* 0.001 rad/s, 抬头为正 (占用原 roll_cdeg 槽位;
                                 平衡步兵无横滚, 改传俯仰角速度供云台基座振荡前馈) */
} Chassis_Fb_State_s;

/* 0x315 LEG (100 Hz) */
typedef struct
{
    uint16_t len_l_mm;
    uint16_t len_r_mm;
    int16_t support_l_n;
    int16_t support_r_n;
} Chassis_Fb_Leg_s;

/* 0x316 STATUS (50~100 Hz) */
typedef struct
{
    uint16_t power_w;
    uint16_t limit_w;
    uint8_t mode; /* ChassisMode_e */
    uint8_t fault; /* FaultLevel_e */
    uint8_t flags; /* CHASSIS_STATUS_* */
    uint8_t supercap_pct;
} Chassis_Fb_Status_s;

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制 (度制, deg/s, deg/s^2)
    float yaw;
    float pitch;
    float pitch_v;
    float chassis_rotate_wz;
    /* 自瞄轨迹前馈 (度制): 来自 VisionToGimbal yaw_vel/yaw_acc/pitch_vel/pitch_acc */
    float yaw_vel;
    float yaw_acc;
    float pitch_vel;
    float pitch_acc;

    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    uint8_t fair_flag;
    loader_mode_e load_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
} Shoot_Ctrl_Cmd_s;

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
    // attitude_t chassis_imu_data;
#endif
    // 后续增加底盘的真实速度
    // float real_vx;
    // float real_vy;
    float real_wz;
    float rest_heat;           // 剩余枪口热量
    float motor_speed[HUBS_NUMBER]; // 电机速度
    float motor_current[HUBS_NUMBER]; // 电机电流
    uint8_t chassis_level;
    uint16_t chassis_power_limit;
    uint16_t chassis_power;
    uint16_t chassis_cap_current;
    Bullet_Speed_e bullet_speed; // 弹速限制
    Enemy_Color_e enemy_color;   // 0 for blue, 1 for red
} Chassis_Upload_Data_s;

typedef struct
{
    attitude_t gimbal_imu_data;
    float yaw_motor_single_round_angle;
} Gimbal_Upload_Data_s;

typedef struct
{
    shoot_mode_e shoot_mode;
    uint8_t fair_flag;
    loader_mode_e load_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
} Shoot_Upload_Data_s;

typedef struct
{
    motor_data motor[4];
    uint8_t SuperCapReady;
    uint16_t ChassisPower;
    float chassis_power_mx;
    uint8_t buffer_energy;
    /* data */
}Chassis_Upload_CAP_s;

#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

typedef union float_uint16
{
    float f[1];
    uint16_t u[2];
    /* data */
}float_uint16_t;

#endif // !ROBOT_DEF_H