/**
 * @file fsm_core.h
 * @brief 三层状态机核心: 电源层 + 事件/仲裁层 + 子状态机调度 (PDF 13)
 */
#ifndef CHASSIS_FSM_CORE_H
#define CHASSIS_FSM_CORE_H

#include "chassis_def.h"
#include "fsm_power.h"
#include "fsm_mature.h"
#include "fsm_recovery.h"
#include "fsm_jump.h"
#include "fsm_flight.h"
#include "fsm_step.h"

typedef struct
{
    FsmPower_t power;
    FsmMature_t mature;
    FsmRecovery_t recovery;
    FsmJump_t jump;
    FsmFlight_t flight;
    FsmStep_t step;

    uint8_t estop;
    uint8_t overtime; /* 特殊动作超时锁 (PDF 11.5), 需操作手急停确认清除 */
    ChassisMode_e mode;
    float mode_time;
    uint8_t initialized;
} FsmCore_t;

void FsmCore_Init(FsmCore_t *fsm);

/* 急停请求 (遥控/键鼠) */
void FsmCore_RequestEstop(FsmCore_t *fsm, uint8_t estop);

/**
 * @param healthy 电源/传感器/电机基本正常, 允许 Resurrection
 */
void FsmCore_Step(FsmCore_t *fsm, ChassisCtx_t *ctx,
                  const ChassisDetect_t *detect, uint8_t healthy, float dt);

ChassisMode_e FsmCore_Mode(const FsmCore_t *fsm);

#endif /* CHASSIS_FSM_CORE_H */
