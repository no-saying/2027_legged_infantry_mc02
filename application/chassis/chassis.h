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

/* 轮毂辨识 USB 命令: mode 0=停 1=摩擦扫点 2=速度阶跃; side 0=左 1=右 2=双 */
void ChassisWheelIdentCommand(uint8_t mode, uint8_t side, float amp);

/* 主控制平衡使能开关: USB 命令 B,1 使能 / B,0 关闭, 默认 0(安全)。
 * 关闭时 MATURE 也只做安全保持(零力矩), 台架架起车体时不会空转轮子。 */
extern volatile uint8_t chassis_balance_arm;
/* 台架"只开气弹簧补偿"开关: C,1 开 / C,0 关. 不 arm、不跑任何环,
 * 只给左右前关节常值补偿力矩, 其余输出全零. */
extern volatile uint8_t chassis_gas_comp_only;

/* 安全硬停锁存状态 (USB 遥测诊断用); B,1 上升沿清除 */
uint8_t ChassisHardStopActive(void);

/* 调度诊断: ChassisTask 原始周期与调用计数 */
float ChassisLoopDtMs(void);
uint32_t ChassisLoopCount(void);
uint32_t ChassisCyccntSnap(void);
uint32_t ChassisDwtUsSnap(void);
uint32_t ChassisBodyUs(void);
uint32_t ChassisTickSnap(void);

/**
 * @brief 底盘应用任务,放入实时系统以一定频率运行
 *
 */
void ChassisTask();

#endif // CHASSIS_H