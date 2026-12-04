/**
 * @file contact_detect.h
 * @brief 触地/离地检测 (PDF 11.1), 200 Hz 调用
 *
 * 离地: 支持力 < k_low * 静态单腿载荷, 持续 T_off。
 * 触地: 判据 A(腿长速度反向) 或 B(空中伸腿峰值回落), 持续 10 ms。
 */
#ifndef CHASSIS_CONTACT_DETECT_H
#define CHASSIS_CONTACT_DETECT_H

#include "chassis_def.h"
#include "joint_state.h"
#include "support_force.h"

typedef struct
{
    uint8_t on_ground[CHASSIS_LEG_NUM];
    float off_timer[CHASSIS_LEG_NUM];
    float contact_timer[CHASSIS_LEG_NUM];
    float peak_extension[CHASSIS_LEG_NUM]; /* 本次空中伸腿速度峰值 */
    uint8_t initialized;
} ContactDetect_t;

void ContactDetect_Init(ContactDetect_t *cd);
void ContactDetect_Reset(ContactDetect_t *cd);

/**
 * @param enable_contact 1 = 允许触地判据 (Mature/Flight/Jump 空中阶段)
 * @param gyro_mode 1 = 小陀螺模式, 离地消抖放宽到 100ms (PDF 11.1)
 * @param dt 检测周期 (200 Hz -> 0.005)
 */
void ContactDetect_Update(ContactDetect_t *cd, const JointState_t *joints,
                          const SupportForce_t *support, uint8_t enable_contact,
                          uint8_t gyro_mode, float dt, ChassisDetect_t *detect);

#endif /* CHASSIS_CONTACT_DETECT_H */
