#ifndef CHASSIS_ESTIMATE_H
#define CHASSIS_ESTIMATE_H
#include "chassis_internal.h"
/* 1 kHz: 传感器快照 -> 故障计数清理 -> 估计层 -> ctx.sensor 打包 */
void ChassisEstimate_Update(Chassis_t *c, float dt);
#endif
