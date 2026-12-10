/**
 * @file fsm_power.h
 * @brief 第一层: 电源状态 Dead / Resurrection / Working (PDF 13.2)
 */
#ifndef CHASSIS_FSM_POWER_H
#define CHASSIS_FSM_POWER_H

#include "chassis_def.h"

#define FSM_POWER_RESURRECT_TIME 1.0f
/* 失能期间持续检测: 电机/IMU 重新全部在线后, 必须连续 healthy 满 1 s
 * 才恢复控制; 中途再掉线就清零重新计时。用真实毫秒 (HAL_GetTick) 计时,
 * 不按控制拍累加, 否则控制任务被拖慢时 1 s 会变成几十秒。
 * Dead -> Resurrection 立即完成, 1 s 稳定期在 Resurrection 里判。 */
#define FSM_POWER_RESURRECT_MS 1000U

typedef struct
{
    ChassisMode_e state;
    float timer;
    uint32_t last_ms;
    uint8_t timing_init;
    uint8_t initialized;
} FsmPower_t;

void FsmPower_Init(FsmPower_t *p);

/**
 * @param healthy 上电且传感器/电机正常
 * @param forced  急停或异常锁
 * @param now_ms  真实毫秒时基 (HAL_GetTick)
 * @return 目标电源状态 (DEAD / RESURRECTION / MATURE)
 */
ChassisMode_e FsmPower_Step(FsmPower_t *p, uint8_t healthy, uint8_t forced,
                            float dt, uint32_t now_ms, ChassisMode_e current);

#endif /* CHASSIS_FSM_POWER_H */
