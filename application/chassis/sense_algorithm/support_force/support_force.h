/**
 * @file support_force.h
 * @brief 由虚拟腿力估算左右支持力
 *
 * 输入为 joint_state 的 (F_l, M_theta) 与 (l, theta)。
 * 支撑力取虚拟力的竖直分量:
 *   N_i = F_l·cosθ + M_theta·sinθ / l
 * 符号/比例需在台架上用静态载荷再校一次(TODO)。
 */
#ifndef CHASSIS_SUPPORT_FORCE_H
#define CHASSIS_SUPPORT_FORCE_H

#include "chassis_def.h"
#include "joint_state.h"

typedef struct
{
    float force[CHASSIS_LEG_NUM]; /* [LEFT, RIGHT], N */
    float ltr;                    /* 左右支持力比 (L-R)/(L+R) */
    uint8_t valid;
} SupportForce_t;

void SupportForce_Update(const JointState_t *joints, float body_pitch,
                         SupportForce_t *out);

#endif /* CHASSIS_SUPPORT_FORCE_H */
