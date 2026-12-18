#ifndef SHOOT_H
#define SHOOT_H

#include <stdint.h>

/**
 * @brief 发射初始化,会被RobotInit()调用
 *
 */
void ShootInit();

/**
 * @brief 发射任务
 *
 */
void ShootTask();

/**
 * @brief 摩擦轮是否在转 (指令开启 或 轮子仍在惯性旋转).
 * 供云台板 INS 在摩擦轮运行期间对加速度做低通, 抑制摩擦轮振动假姿态.
 */
uint8_t Shoot_FrictionActive(void);

#endif // SHOOT_H