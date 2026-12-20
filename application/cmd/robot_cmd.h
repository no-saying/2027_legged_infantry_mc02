#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H


/**
 * @brief 机器人核心控制任务初始化,会被RobotInit()调用
 * 
 */
void RobotCMDInit();

/**
 * @brief 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率)
 * 
 */
void RobotCMDTask();

void chassisCANSendCommands();

/**
 * @brief 获取底盘俯仰角速度 (来自 0x311 反馈), 供云台基座振荡前馈
 * @return rad/s, 抬头为正
 */
float RobotCMD_GetChassisPitchRate(void);

/**
 * @brief 获取底盘偏航角速度 (来自 0x311 反馈), 供云台相对关节速度前馈
 * @return rad/s, 逆时针为正 (与 IMU/云台 yaw 同向)
 */
float RobotCMD_GetChassisYawRate(void);

/* 调试遥测: 上板 SBUS 边沿/请求脉冲状态 (USB RCR 行) */
typedef struct
{
    uint8_t online;
    uint8_t robot_state;
    int8_t sd_now;
    int8_t sd_last;
    uint8_t sd_init;
    uint8_t recovery_request;
    uint8_t step_request;
    uint16_t recovery_pulse;
    uint16_t step_pulse;
    uint16_t leg_target_mm;
    uint8_t tx_motion_flags;
} RobotCmdDebug_s;
void RobotCMD_GetDebugStatus(RobotCmdDebug_s *out);

#endif // !ROBOT_CMD_H