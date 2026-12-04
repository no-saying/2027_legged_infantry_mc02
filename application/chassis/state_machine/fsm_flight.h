/**
 * @file fsm_flight.h
 * @brief 第三层: Flight (被动腾空) 子状态机 (PDF 13.9)
 */
#ifndef CHASSIS_FSM_FLIGHT_H
#define CHASSIS_FSM_FLIGHT_H

#include "chassis_def.h"
#include "chassis_config.h"

typedef enum
{
    FSM_FLIGHT_INIT = 0,
    FSM_FLIGHT_AIR,
    FSM_FLIGHT_RETURN
} FsmFlightPhase_e;

typedef struct
{
    FsmFlightPhase_e phase;
    float time;
} FsmFlight_t;

void FsmFlight_Enter(FsmFlight_t *f, ChassisCtx_t *ctx);
/* @return 1 = 已完成, 可回 Mature */
int FsmFlight_Step(FsmFlight_t *f, ChassisCtx_t *ctx,
                   const ChassisDetect_t *detect, float dt);

#endif /* CHASSIS_FSM_FLIGHT_H */
