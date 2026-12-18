#ifndef CHASSIS_GUARD_H
#define CHASSIS_GUARD_H
#include "chassis_internal.h"
/* 1 kHz: 大摆角/过死点判据, 更新 c->swing_recover 状态 */
void ChassisGuard_Update(Chassis_t *c);
#endif
