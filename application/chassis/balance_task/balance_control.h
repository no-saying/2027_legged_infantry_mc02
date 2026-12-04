/**
 * @file balance_control.h
 * @brief 十维 LQR: U = -K [m ⊙ clamp(X - X_ref)] + U_d
 */
#ifndef CHASSIS_BALANCE_CONTROL_H
#define CHASSIS_BALANCE_CONTROL_H

#include "chassis_def.h"
#include "chassis_model.h"
#include "lqr_gain.h"

typedef struct
{
    float K[4][10];
    float x_err[10];
    float u_d[4];   /* 辨识表查出的平衡前馈 */
    float u[4];
    uint8_t valid;
} BalanceControl_t;

void BalanceControl_Init(BalanceControl_t *bc);

/**
 * @param leg_len [LEFT, RIGHT]
 * @param out     四维虚拟输入 [T_wl, T_wr, T_bl, T_br]
 * @return 0 成功, -1 模型非法
 */
int BalanceControl_Update(BalanceControl_t *bc, const ChassisState_t *state,
                          const ChassisRef_t *ref, const float leg_len[2],
                          ChassisVirtualInput_t *out);

#endif /* CHASSIS_BALANCE_CONTROL_H */
