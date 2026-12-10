#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>

/**
 * @brief 底盘应用初始化,请在开启rtos之前调用(目前会被RobotInit()调用)
 *
 */
void ChassisInit();

/* 台架调试接口与录波已拆到 chassis_debug/ (2026-12-10). */
#include "chassis_debug/chassis_debug.h"
#include "chassis_debug/chassis_debug_usb.h"

/* 主控制平衡使能开关: USB 命令 B,1 使能 / B,0 关闭, 默认 0(安全)。
 * 关闭时 MATURE 也只做安全保持(零力矩), 台架架起车体时不会空转轮子。 */
extern volatile uint8_t chassis_balance_arm;

/**
 * @brief 底盘应用任务,放入实时系统以一定频率运行
 *
 */
void ChassisTask();

#endif // CHASSIS_H