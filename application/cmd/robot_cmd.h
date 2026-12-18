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

#endif // !ROBOT_CMD_H