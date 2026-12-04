/**
 * @file joint_state.h
 * @brief 4 路 DM 编码器/力矩 -> 左右虚拟腿状态
 *
 * 流程:
 *   e_id[4] (ID1..ID4) -> joint_calibration -> q_active[4]
 *   q_active -> LegKinematics_Forward/Velocity -> (l, theta, l_dot, theta_dot)
 *   tau_id[4] -> A^-T -> tau_active -> LegKinematics_JointToVirtual -> (F_l, M_theta)
 *
 * 侧别: leg[0] = 物理左, leg[1] = 物理右。
 */
#ifndef CHASSIS_JOINT_STATE_H
#define CHASSIS_JOINT_STATE_H

#include "chassis_def.h"

typedef struct
{
    float length;        /* l, m */
    float swing;         /* theta, rad */
    float length_dot;    /* l_dot, m/s */
    float swing_dot;     /* theta_dot, rad/s */
    float force_l;       /* 虚拟腿方向力 N */
    float moment_theta;  /* 虚拟腿摆矩 N·m */
    float tau_front;     /* 前端关节力矩 N·m */
    float tau_rear;      /* 后端关节力矩 N·m */
    uint8_t valid;
} LegState_t;

typedef struct
{
    LegState_t leg[CHASSIS_LEG_NUM]; /* [0]=LEFT, [1]=RIGHT */
    float q_active[4];               /* [thigh_L, rocker_L1, thigh_R, rocker_R1] */
    float q_rate_active[4];
    float tau_active[4];
} JointState_t;

void JointState_Init(void);

/**
 * @param e_id       DM 编码器角, ID 顺序 [ID1, ID2, ID3, ID4]
 * @param e_rate_id  DM 编码器角速度, 同一顺序
 * @param tau_id     DM 反馈力矩, 同一顺序
 */
void JointState_Update(const float e_id[4], const float e_rate_id[4],
                       const float tau_id[4], JointState_t *out);

#endif /* CHASSIS_JOINT_STATE_H */
