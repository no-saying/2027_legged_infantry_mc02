/**
 * @file chassis_debug_usb.h
 * @brief 底盘侧 USB 上位机 (调试) 命令接口
 *
 * 协议解析 (v/w/estop、B,1 arm、W/J/H/L/S 台架命令、V 录波开关) 在
 * modules/master_machine/master_process.c; 这里只负责底盘侧的:
 *   - USB 初始化 (VisionInit)
 *   - 1 kHz 泵收 (VisionProcess)
 *   - 上位机急停 / 速度、航向角速度参考
 *   - 反馈发送 (VisionSend)
 *
 * 全部属于调试阶段功能: CHASSIS_DEBUG_ENABLE=0 时不编译,
 * chassis.c 的调用点也被去掉 (释放后 arm 需由遥控/状态机给出)。
 */
#ifndef CHASSIS_DEBUG_USB_H
#define CHASSIS_DEBUG_USB_H

#include "chassis_def.h"
#include "chassis_debug.h" /* CHASSIS_DEBUG_ENABLE 总开关 */

/* 初始化 USB 接收 (原 chassis.c 的 VisionInit(NULL,NULL), 仅 CHASSIS_BOARD) */
void ChassisDebugUsb_Init(void);
/* 1 kHz: 解析 USB 字节 (原 VisionProcess) */
void ChassisDebugUsb_Poll(void);
/* 上位机急停 (V 命令之外的 E/B 等由 master_process 处理) */
uint8_t ChassisDebugUsb_Estop(void);
/* USB 单底盘调试的原始运动命令；不积分位置、不修改控制参考。 */
void ChassisDebugUsb_ApplyCommand(ChassisCtx_t *ctx);
/* 反馈发送 (原 VisionSend) */
void ChassisDebugUsb_Send(void);

#endif /* CHASSIS_DEBUG_USB_H */
