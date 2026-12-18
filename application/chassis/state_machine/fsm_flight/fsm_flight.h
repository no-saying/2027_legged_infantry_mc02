/**
 * @file fsm_flight.h
 * @brief 第三层: Flight (被动腾空) 子状态机 (PDF 13.9)
 *
 * 2026-12-10: 按文档 13.9 实现 Air 逻辑:
 *   - 进入时按速度方向单边限幅锁存位置偏差 Δs；
 *   - 空中只保留腿摆角/角速度通道 (掩码 0x0F0)；
 *   - 悬空腿恒下推 80 N 主动伸腿 (接近最大腿长后撤力)，触地腿沿用腿长 PID；
 *     双腿悬空时按腿长差做差动同步，保证两侧同时伸腿；
 *   - 悬空腿轮矩置零；双腿连续触地 20 ms -> Return，位置参考带 Δs 交回 Mature。
 */
#ifndef CHASSIS_FSM_FLIGHT_H
#define CHASSIS_FSM_FLIGHT_H

#include "chassis_def.h"
#include "sensor_snapshot.h"
#include "chassis_estimator.h"
#include "leg_length_ctrl.h"
#include "balance_control.h"

typedef enum
{
    FSM_FLIGHT_INIT = 0,
    FSM_FLIGHT_AIR,
    FSM_FLIGHT_RETURN
} FsmFlightPhase_e;

typedef struct
{
    const SensorRaw_t *raw;
    const ChassisEstimator_t *estimator;
    ChassisCtx_t *ctx;
    const ChassisDetect_t *detect;
    LegLengthCtrl_t *leg_ctrl;
    BalanceControl_t *balance;
    ChassisVirtualInput_t *virtual_input;
    uint32_t tick;
    uint8_t armed;
} FsmFlightIo;

typedef struct
{
    FsmFlightIo io;
    FsmFlightPhase_e phase;
    float time;
    float ds;        /* 腾空前的位置偏差 (交回 Mature) */
    float speed_cmd; /* 锁存的速度指令 */
    float height_cmd; /* 腾空前高度指令 */
    float land_time;  /* 双腿触地连续确认时间 */
    uint8_t output_valid;
} FsmFlight_t;

#define FSM_FLIGHT_PUSH_N 80.0f   /* 悬空腿主动下推净力 (N) */
#define FSM_FLIGHT_MASK   0x0F0U  /* 只保留腿摆角/角速度通道 */
#define FSM_FLIGHT_PUSH_STOP_MARGIN_M 0.030f /* 离最大腿长此距离内撤销额外推力 */
#define FSM_FLIGHT_LAND_CONFIRM_S 0.020f      /* 双腿触地确认时间 */
#define FSM_FLIGHT_SYNC_GAIN_N_PER_M 2500.0f  /* 双腿悬空时按腿长差同步伸腿 */
#define FSM_FLIGHT_PUSH_MAX_N 260.0f          /* 单腿净推力上限 (N) */

void FsmFlight_Bind(FsmFlight_t *f, const FsmFlightIo *io);
void FsmFlight_Enter(FsmFlight_t *f, ChassisCtx_t *ctx);
int FsmFlight_Step(FsmFlight_t *f, ChassisCtx_t *ctx,
                   const ChassisDetect_t *detect, float dt);

#endif /* CHASSIS_FSM_FLIGHT_H */
