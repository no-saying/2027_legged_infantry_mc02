/**
 * @file fsm_power.h
 * @brief 第一层: 电源状态 Dead / Resurrection / Working (PDF 13.2)
 */
#ifndef CHASSIS_FSM_POWER_H
#define CHASSIS_FSM_POWER_H

#include "chassis_def.h"

#define FSM_POWER_RESURRECT_MS 100U
#define FSM_POWER_RESURRECT_TIME ((float)FSM_POWER_RESURRECT_MS * 0.001f)
/* 失能期间持续检测: 电机重新全部在线且 IMU 有效后, 连续 healthy 满 100 ms
 * 才恢复控制; 中途再掉线就清零重新计时。用真实毫秒 (HAL_GetTick) 计时,
 * 每拍只更新计时并返回，不循环等待或延时，不阻塞底盘主任务。
 * Dead -> Resurrection 立即完成, 100 ms 稳定期在 Resurrection 里判。 */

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
 * @param healthy 六电机 Daemon 在线且现有 IMU 数据有效（INS 不另加 Daemon）
 * @param forced  急停或异常锁
 * @param now_ms  真实毫秒时基 (HAL_GetTick)
 * @return 目标电源状态 (DEAD / RESURRECTION / MATURE)
 */
ChassisMode_e FsmPower_Step(FsmPower_t *p, uint8_t healthy, uint8_t forced,
                            float dt, uint32_t now_ms, ChassisMode_e current);

#endif /* CHASSIS_FSM_POWER_H */
