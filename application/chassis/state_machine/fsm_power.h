/**
 * @file fsm_power.h
 * @brief 第一层: 电源状态 Dead / Resurrection / Working (PDF 13.2)
 */
#ifndef CHASSIS_FSM_POWER_H
#define CHASSIS_FSM_POWER_H

#include "chassis_def.h"

#define FSM_POWER_RESURRECT_TIME 1.0f

typedef struct
{
    ChassisMode_e state;
    float timer;
    uint8_t initialized;
} FsmPower_t;

void FsmPower_Init(FsmPower_t *p);

/**
 * @param healthy 上电且传感器/电机正常
 * @param forced  急停或异常锁
 * @return 目标电源状态 (DEAD / RESURRECTION / MATURE)
 */
ChassisMode_e FsmPower_Step(FsmPower_t *p, uint8_t healthy, uint8_t forced,
                            float dt, ChassisMode_e current);

#endif /* CHASSIS_FSM_POWER_H */
