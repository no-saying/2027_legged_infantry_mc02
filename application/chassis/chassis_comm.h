#ifndef CHASSIS_COMM_H
#define CHASSIS_COMM_H
#include "chassis_internal.h"
/* 1 kHz: 订阅命令/功率/云台反馈, 合流 CAN 命令, 触发 UI 初始化 */
void ChassisComm_Poll(Chassis_t *c);
#endif
