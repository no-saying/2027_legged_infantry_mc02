#ifndef CHASSIS_DETECT_H
#define CHASSIS_DETECT_H
#include "chassis_internal.h"
/* 200 Hz: 触地/异常/台阶/起跳窗/过坎检测 (内部按 DETECT_PERIOD 分频) */
void ChassisDetect_Update(Chassis_t *c, uint32_t tick);
#endif
