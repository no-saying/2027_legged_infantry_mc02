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

/* 第二层事件层输出 (文档 13.3) */
typedef struct
{
    uint8_t abnormal;    /* 异常锁定 (Dangerous/Dead/OverTurn/超时) */
    uint8_t need_flight; /* 仅 Mature 下更新 */
    uint8_t need_jump;
    uint8_t need_step;
} FsmEvents_t;

typedef struct
{
    FsmPower_t power;
    FsmMature_t mature;
    FsmRecovery_t recovery;
    FsmJump_t jump;
    FsmFlight_t flight;
    FsmStep_t step;

    uint8_t estop;
    uint8_t zero_force;   /* 遥控/链路 ZERO_FORCE 请求 (区别于 estop/DEAD) */
    uint8_t overtime; /* 特殊动作超时锁 (PDF 11.5), 需操作手急停确认清除 */
    uint8_t abnormal_lock; /* 异常锁定, 恢复后保持 50 ms (文档 13.3) */
    float abnormal_time;
    FsmEvents_t events;
    uint8_t recovery_request; /* 操作手请求进入 Recovery (起身/重新 arm) */
    uint8_t step_request;     /* 操作手请求执行一次上台阶 (SD 0->671 边沿) */
    ChassisMode_e mode;
    float mode_time;
    float cross_bank_grace; /* 过坎结束后短时抑制误触发 Flight */
    uint8_t initialized;
} FsmCore_t;

void FsmCore_Init(FsmCore_t *fsm);

/* 急停请求 (故障/显式急停 -> DEAD) */
void FsmCore_RequestEstop(FsmCore_t *fsm, uint8_t estop);

/* 遥控 ZERO_FORCE 硬停请求 (进入 CHASSIS_MODE_ZERO_FORCE, 区别于 DEAD) */
void FsmCore_RequestZeroForce(FsmCore_t *fsm, uint8_t zero_force);

/* 起身/恢复请求: 在 MATURE 仲裁时优先进入 CHASSIS_MODE_RECOVERY。
 * 硬件上下文由 FsmRecovery_Bind 预先绑定, 这里只置请求位。 */
void FsmCore_RequestRecovery(FsmCore_t *fsm);

/* 遥控上台阶请求: 在 MATURE 仲裁时 (无 Jump/Flight) 进入 STEP。 */
void FsmCore_RequestStep(FsmCore_t *fsm);

/* 电机总许可与当前模式无关，避免进入 Flight/Step 后反向撤销许可。 */
void FsmCore_SetControlEnabled(FsmCore_t *fsm, uint8_t enabled,
                               uint32_t tick, uint32_t now_ms);

/**
 * @param healthy 电源/传感器/电机基本正常, 允许 Resurrection
 * @param now_ms  真实毫秒时基 (HAL_GetTick), 电源层用它计时
 */
void FsmCore_Step(FsmCore_t *fsm, ChassisCtx_t *ctx,
                  const ChassisDetect_t *detect, uint8_t healthy, float dt,
                  uint32_t now_ms);

ChassisMode_e FsmCore_Mode(const FsmCore_t *fsm);

#endif /* CHASSIS_FSM_CORE_H */
