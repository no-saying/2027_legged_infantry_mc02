/**
 * @file gimbal_debug.h
 * @brief 云台 USB 调试/辨识接口 (GIMBAL_DEBUG_ENABLE=1 时启用)
 *
 * USB 文本命令 (VCP, 行尾 \n):
 *   yaw,pitch[,fire]         云台角度目标 (deg): yaw [-180,180], pitch [-15,30]
 *   GT,<yaw_nm>,<pitch_nm>[,<ms>]  直接力矩 (OPEN_LOOP, N·m), 超时自动归零
 *   GS                             立即停止直接力矩并清除 USB 角度目标
 *   E,1                            急停 (同时清除直接力矩/USB 目标)
 *
 * 直接力矩符号: yaw 正 = 逆时针 (顺时针为负); pitch 正 = 抬头 (电机正方向).
 * 力矩幅值默认钳位 GIMBAL_DEBUG_TORQUE_LIMIT_NM, 超时默认 200 ms.
 */
#ifndef GIMBAL_DEBUG_H
#define GIMBAL_DEBUG_H

#include <stdint.h>

#define GIMBAL_DEBUG_TORQUE_LIMIT_NM 2.0f
#define GIMBAL_DEBUG_TIMEOUT_DEFAULT_MS 200U
#define GIMBAL_DEBUG_TIMEOUT_MAX_MS 5000U
/* 辨识软限位: 超过即撤销力矩/停机, 需 GS 清除后重新开始 */
#define GIMBAL_DEBUG_PITCH_MIN_DEG (-15.0f)
#define GIMBAL_DEBUG_PITCH_MAX_DEG 30.0f
#define GIMBAL_DEBUG_YAW_LIMIT_DEG 90.0f   /* 相对本次辨识起始 yaw 的 ±90° */
#define GIMBAL_DEBUG_SPEED_LIMIT_RADPS 8.0f
#define GIMBAL_DEBUG_LOOKAHEAD_S 0.05f

typedef struct
{
    float imu_yaw_total_deg;
    float imu_yaw_deg;
    float imu_pitch_deg;
    float imu_roll_deg;
    float gyro_rads[3];
    float yaw_pos_rad;
    float yaw_vel_rads;
    float yaw_torque_ref_nm;
    float yaw_torque_out_nm;
    float yaw_speed_ref;
    float pitch_pos_rad;
    float pitch_vel_rads;
    float pitch_torque_ref_nm;
    float pitch_torque_out_nm;
    float pitch_speed_ref;
    uint8_t yaw_online;
    uint8_t pitch_online;
    uint8_t debug_torque_active;
} GimbalDebugSample_s;

void GimbalDebug_Init(void);
void GimbalDebug_Task(void);

/* 直接力矩辨识命令: 写 pid_ref, 电机切 OPEN_LOOP; timeout_ms=0 用默认 200ms */
void GimbalDebug_CommandTorque(float yaw_nm, float pitch_nm, uint32_t timeout_ms);
void GimbalDebug_Stop(void);
uint8_t GimbalDebug_IsTorqueActive(void);
uint8_t GimbalDebug_GetTorque(float *yaw_nm, float *pitch_nm);
/* 辨识软限位触发: 撤销当前力矩但保留 yaw 原点 (需 GS 清除) */
void GimbalDebug_TripLimit(void);
void GimbalDebug_SetYawOrigin(float yaw_deg);
uint8_t GimbalDebug_GetYawOrigin(float *yaw_deg);

/* 采集当前云台状态 (供 USB GID 遥测行) */
void GimbalDebug_GetSample(GimbalDebugSample_s *out);

/* USB GR 命令: 读取 yaw/pitch DM4310 的 PMAX/VMAX/TMAX (寄存器 0x15/0x16/0x17) */
void GimbalDebug_RequestRegisterDump(void);
uint8_t GimbalDebug_TakeRegisterDumpRequest(void);
void GimbalDebug_SetRegisterDump(const float vals[6]);
uint8_t GimbalDebug_TakeRegisterDump(float out[6]);

#endif /* GIMBAL_DEBUG_H */
