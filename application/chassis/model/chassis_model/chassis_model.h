/**
 * @file chassis_model.h
 * @brief 串联腿十维线性模型: A_orig / B_u / B_x / B_offset -> A_L / B_L / U_d
 *
 * 对应 PDF 第 3~6 节:
 *   A_orig Θ̈ = B_u U + B_x X_sub + B_offset        (33)
 *   Ẍ_acc = T_acc Θ̈                               (35)
 *   A_L / B_L 十阶连续系统                           (36)
 *   U_d = (B_u^T B_u)^-1 B_u^T (-B_offset)         (63)
 *
 * 输入 l_l / l_r 为物理左/右虚拟腿长(由 leg_kinematics 得到)。
 * 所有参数来自 model_generated.h (MJCF 提取/拟合)。
 */
#ifndef CHASSIS_MODEL_H
#define CHASSIS_MODEL_H

#include "chassis_def.h"

typedef struct
{
    float a_orig[5][5];
    float b_u[5][4];
    float b_x[5][3];
    float b_offset[5];
    float t_acc[5][5];

    float a_l[10][10];
    float b_l[10][4];
    float u_d[4];

    float leg_len[CHASSIS_LEG_NUM]; /* [0]=physical left, [1]=physical right */
    uint8_t valid;
} ChassisModel_t;

void ChassisModel_Init(void);

/**
 * @brief 按当前左右腿长更新线性模型与静平衡前馈
 * @return 0 成功, -1 参数/腿长非法
 */
int ChassisModel_Update(float leg_len_left, float leg_len_right);

const ChassisModel_t *ChassisModel_Get(void);

#endif /* CHASSIS_MODEL_H */
