/**
 * @file cross_bank.h
 * @brief 5 cm 小坎检测与动作叠加 (PDF 14), 200 Hz
 */
#ifndef CHASSIS_CROSS_BANK_H
#define CHASSIS_CROSS_BANK_H

#include "chassis_def.h"
#include "joint_state.h"
#include "wheel_odometry.h"

/* Detection and Mature reference generation share the same pitch offset. */
#define CROSS_BANK_PITCH_BIAS_RAD (2.0f * 0.017453292519943295f)
#define CROSS_BANK_PITCH_BIAS_RATE_RAD_S (120.0f * 0.017453292519943295f)
#define CROSS_BANK_LEG_REF 0.10f
#define CROSS_BANK_WHEEL_BIAS 4.0f

typedef struct
{
    uint8_t active;
    float time;
    float leg_ref;      /* 过坎收腿目标 0.15 m */
    float wheel_bias;   /* 轮力矩偏置 +2.0 N·m */
    float pitch_bias;   /* 俯仰偏置幅值 +2° (方向由行进方向决定) */
} CrossBankSide_t;

typedef struct
{
    CrossBankSide_t side[CHASSIS_LEG_NUM];
    float timer[CHASSIS_LEG_NUM];
    float cooldown[CHASSIS_LEG_NUM];
    float prev_swing_dot[CHASSIS_LEG_NUM];
    float grace;
    uint8_t initialized;
} CrossBank_t;

void CrossBank_Init(CrossBank_t *cb);
void CrossBank_Reset(CrossBank_t *cb);

void CrossBank_Update(CrossBank_t *cb, const ChassisState_t *state,
                      const JointState_t *joints, const WheelOdometry_t *odom,
                      uint8_t mode, uint8_t allowed, float dt,
                      ChassisDetect_t *detect);

const CrossBankSide_t *CrossBank_Get(const CrossBank_t *cb, int side);

#endif /* CHASSIS_CROSS_BANK_H */
