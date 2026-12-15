/**
 * @file balance_control.h
 * @brief 十维 LQR 反馈与限幅稳态积分；配平前馈当前不叠加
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
    /* 稳态积分: 消除恒定偏置 (速度/俯仰), 误差小且持续稳定后才接入 */
    float i_sd;
    float i_thb;
    uint16_t int_hold;
    uint8_t int_on;
    uint8_t valid;
    uint8_t int_inhibit; /* 交接/失去承重时由调用方禁止积分 */
    /* 速度误差钳位 (m/s): 默认 1.0; 交接过渡期调用方设为 0.12,
     * 避免残速 (速度增益 ~19) 把轮矩顶到 3 N·m 上限。 */
    float speed_err_limit;
    /* 轮矩限幅: 默认 3 N·m; 交接起步阶段由调用方临时放到 4 N·m */
    float wheel_limit;
} BalanceControl_t;

void BalanceControl_Init(BalanceControl_t *bc);
void BalanceControl_SetIntegralEnabled(BalanceControl_t *bc, uint8_t enabled);

/**
 * @param leg_len [LEFT, RIGHT]
 * @param out     四维虚拟输入 [T_wl, T_wr, T_bl, T_br]
 * @return 0 成功, -1 模型非法
 */
int BalanceControl_Update(BalanceControl_t *bc, const ChassisState_t *state,
                          const ChassisRef_t *ref, const float leg_len[2],
                          ChassisVirtualInput_t *out);

#endif /* CHASSIS_BALANCE_CONTROL_H */
