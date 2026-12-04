/**
 * @file chassis_def.h
 * @brief 底盘控制公共定义：模式、故障等级、十维状态、四维虚拟输入、参考量、传感器快照
 *
 * 对应文档: 《串联腿机器人建模与控制开源文档》
 *   - 状态/输入定义见 3.1
 *   - 状态机模式见 13.2 / 13.11
 *   - 异常等级见 11.2
 *
 * 说明: 本文件只放数据结构与枚举, 不放具体参数(参数见 chassis_config.h),
 *       所有子模块通过 ChassisCtx_t 共享同一份上下文。
 */
#ifndef CHASSIS_DEF_H
#define CHASSIS_DEF_H

#include <stdint.h>

#define CHASSIS_STATE_DIM   10   /* [s, s_dot, phi, phi_dot, th_l, th_l_dot, th_r, th_r_dot, th_b, th_b_dot] */
#define CHASSIS_INPUT_DIM   4    /* [T_wl, T_wr, T_bl, T_br] */
#define CHASSIS_LEG_NUM     2
#define CHASSIS_WHEEL_NUM   2

/* 控制模式 (文档 13 第三层子状态机) */
typedef enum
{
    CHASSIS_MODE_DEAD = 0,     /* 无供电/故障: 输出全零 */
    CHASSIS_MODE_RESURRECTION, /* 上电但尚未就绪 */
    CHASSIS_MODE_MATURE,       /* 稳态平衡 */
    CHASSIS_MODE_RECOVERY,     /* 倒地恢复 */
    CHASSIS_MODE_JUMP,         /* 主动跳跃 */
    CHASSIS_MODE_FLIGHT,       /* 被动腾空 */
    CHASSIS_MODE_STEP,         /* 上台阶 (Onestep/Twostep) */
} ChassisMode_e;

/* 工作模式 (文档 13.11, 与主控制模式正交) */
typedef enum
{
    CHASSIS_WORK_DEPART = 0, /* 底盘航向独立, 绝对航向 */
    CHASSIS_WORK_FOLLOW,     /* 跟随云台 */
    CHASSIS_WORK_GYRO,       /* 小陀螺, 绝对航向 */
} ChassisWorkMode_e;

/* 上台阶类型 */
typedef enum
{
    CHASSIS_STEP_ONESTEP = 0,
    CHASSIS_STEP_TWOSTEP,
} ChassisStepType_e;

/* 异常等级 (文档 11.2) */
typedef enum
{
    FAULT_ALL_STABLE = 0,
    FAULT_WARN,
    FAULT_DANGEROUS,
    FAULT_DEAD,
    FAULT_OVER_TURN,
} FaultLevel_e;

/* 十维状态 X = [s, s_dot, phi, phi_dot, theta_ll, theta_ll_dot, theta_lr, theta_lr_dot, theta_b, theta_b_dot] */
typedef struct
{
    float s;            /* 底盘位移 m */
    float s_dot;        /* 底盘速度 m/s */
    float phi;          /* 航向角 rad */
    float phi_dot;      /* 航向角速度 rad/s */
    float theta_l[CHASSIS_LEG_NUM];     /* 左/右虚拟腿摆角 rad */
    float theta_l_dot[CHASSIS_LEG_NUM]; /* 左/右虚拟腿摆角速度 rad/s */
    float theta_b;      /* 机体俯仰角 rad */
    float theta_b_dot;  /* 机体俯仰角速度 rad/s */
} ChassisState_t;

/* 四维虚拟输入 U = [T_wl, T_wr, T_bl, T_br] */
typedef struct
{
    float wheel_torque[CHASSIS_WHEEL_NUM]; /* 左右轮力矩 N·m */
    float leg_torque[CHASSIS_LEG_NUM];     /* 左右虚拟腿摆矩 N·m */
} ChassisVirtualInput_t;

/* 控制参考 */
typedef struct
{
    float position_ref;                  /* s 参考 m */
    float leg_len[CHASSIS_LEG_NUM];      /* 腿长参考 m */
    float leg_len_dot[CHASSIS_LEG_NUM];  /* 腿长速度参考 m/s */
    float leg_swing[CHASSIS_LEG_NUM];    /* 摆角参考 rad */
    float leg_swing_dot[CHASSIS_LEG_NUM];/* 摆角速度参考 rad/s */
    float pitch;                         /* 俯仰参考 rad */
    float pitch_dot;                     /* 俯仰角速度参考 rad/s */
    float speed_ref;                     /* 纵向速度参考 m/s */
    float yaw_ref;                       /* 航向参考 rad */
    float yaw_rate_ref;                  /* 航向角速度参考 rad/s */
    uint16_t gain_mask;                  /* LQR 增益掩码, 按十维状态位排列 */
} ChassisRef_t;

/* 传感器快照 (估计层输入) */
typedef struct
{
    /* 腿部执行器反馈 */
    float leg_len[CHASSIS_LEG_NUM];       /* 虚拟腿长 m (由五连杆解算) */
    float leg_swing[CHASSIS_LEG_NUM];     /* 虚拟腿摆角 rad */
    float leg_len_dot[CHASSIS_LEG_NUM];   /* 腿长速度 m/s */
    float leg_swing_dot[CHASSIS_LEG_NUM]; /* 摆角速度 rad/s */
    float joint_torque[CHASSIS_LEG_NUM][2]; /* 每腿 2 个关节力矩 N·m */

    /* 轮毂反馈 */
    float wheel_speed[CHASSIS_WHEEL_NUM];  /* 轮速 (输出轴) */
    float wheel_current[CHASSIS_WHEEL_NUM];/* 轮力矩电流计数 */

    /* IMU (主/备) */
    float roll, pitch, yaw;      /* rad */
    float gyro[3];               /* rad/s */
    float accel[3];              /* m/s^2 (机体系) */
    uint8_t imu_valid;

    /* 超电/功率 */
    float bus_voltage;           /* V */
    float supercap_energy_pct;   /* 0-100 */
    float referee_power_limit;   /* W */
    uint8_t supercap_ready;

    /* 测距 */
    float distance[2];           /* m */
    uint8_t distance_valid;
} ChassisSensor_t;

/* 检测层输出 (供状态机与参考层使用) */
typedef struct
{
    uint8_t on_ground[CHASSIS_LEG_NUM];
    FaultLevel_e fault;
    uint8_t need_flight;
    uint8_t need_jump;
    uint8_t need_step;
    ChassisStepType_e step_type;
    uint8_t cross_bank[CHASSIS_LEG_NUM];
    uint8_t jump_allowed;
    uint8_t step_allowed;
    float ltr;                   /* 左右支持力比, 防翻用 */
} ChassisDetect_t;

/* 全局上下文: 各子模块共享, 禁止在 1kHz 路径动态分配 */
typedef struct
{
    ChassisState_t state;
    ChassisVirtualInput_t input;
    ChassisRef_t ref;
    ChassisSensor_t sensor;
    ChassisDetect_t detect;

    ChassisMode_e mode;
    ChassisMode_e last_mode;
    ChassisMode_e last_last_mode;
    ChassisWorkMode_e work_mode;

    uint32_t tick;       /* 控制节拍计数 */
} ChassisCtx_t;

#endif /* CHASSIS_DEF_H */
