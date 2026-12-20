/**
 * @file gimbal_def.h
 * @brief 云台状态/参考/力矩/基座姿态结构体与枚举
 *
 * 单位约定: 角度 rad, 角速度 rad/s, 角加速度 rad/s^2, 力矩 N·m, 惯量 kg·m^2.
 * 坐标约定: 关节空间 (yaw=云台偏航, pitch=云台俯仰), 符号与 ins_task bodyframe 对齐
 *           (见 doc/gimbal/云台控制方法及推导.md 第 10 节符号清单).
 */
#ifndef GIMBAL_DEF_H
#define GIMBAL_DEF_H

#include <stdint.h>

#define GIMBAL_AXIS_NUM 2

/* 参考来源: 自瞄(上位机轨迹) / 遥控(摇杆角度) */
typedef enum
{
    REF_SOURCE_NONE = 0,
    REF_SOURCE_AUTO_AIM,   /* 上位机规划轨迹 (θ, θ̇, θ̈) */
    REF_SOURCE_REMOTE,     /* 遥控角度镇定 (θ, vel=acc=0) */
} GimbalRefSource_e;

/* 单轴参考 (位置/速度/加速度) */
typedef struct
{
    float pos;
    float vel;
    float acc;
} GimbalAxisRef_t;

/* 云台参考 (两轴) */
typedef struct
{
    GimbalAxisRef_t yaw;
    GimbalAxisRef_t pitch;
    GimbalRefSource_e source;
} GimbalReference_t;

/* 云台关节空间状态 */
typedef struct
{
    float yaw;       /* rad */
    float yaw_dot;   /* rad/s */
    float pitch;     /* rad */
    float pitch_dot; /* rad/s */
} GimbalState_t;

/* 力矩指令 (计算力矩 + LQR 输出, N·m) */
typedef struct
{
    float yaw;
    float pitch;
} GimbalTorqueCmd_t;

/* 基座姿态: 四元数 q 为计算基准 (避免欧拉角万向锁);
 * 欧拉角字段保留供 Ozone/日志查看, 不参与控制计算.
 * q 由"云台 IMU 四元数 + 编码器关节角"反解 q_base = q_gimbal ⊗ conj(q_gimbal_base),
 * 或由 0x311 的基座俯仰构造; pitch_dot 来自 0x311 pitch_rate_mrads. */
typedef struct
{
    float q[4];       /* 基座姿态四元数 w,x,y,z (body->world), 控制计算用 */
    float pitch;      /* rad, 抬头为正 (仅调试显示) */
    float roll;       /* rad (仅调试显示) */
    float yaw;        /* rad (仅调试显示) */
    float pitch_dot;  /* rad/s, 抬头为正 (0x311) */
    float yaw_dot;    /* rad/s, 逆时针为正 (0x311 wz_mrads) */
} GimbalBaseAttitude_t;

/* 控制模式沿用 robot_def.h 的 gimbal_mode_e, 此处不重复定义 */

#endif /* GIMBAL_DEF_H */
