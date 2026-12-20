/**
 * @file com_observer.h
 * @brief 在线质心/质量辨识 (CoM observer)
 *
 * 目标: 载重移动/晃动导致 m、x_c、y_c 时变时, 在线估计并给出:
 *   - mass / mass_scale : 整车质量与重力前馈缩放
 *   - pitch_trim        : 平衡点 pitch 修正 (快环)
 *   - swing_trim        : 两腿共同摆角配平修正
 *   - leg_force_diff    : 左右腿支撑力差前馈 (y_c)
 * 快环 (新息大时快速逼近) 解决平衡, 小误差时慢速细调。
 *
 * 输入均来自已有估计层; 不依赖外部力传感器。
 */
#ifndef CHASSIS_COM_OBSERVER_H
#define CHASSIS_COM_OBSERVER_H

#include "chassis_def.h"
#include "joint_state.h"
#include "support_force.h"
#include "imu_attitude.h"

typedef struct
{
    /* 输出 */
    float mass;            /* kg, 整车总质量估计 */
    float mass_scale;      /* mass / 标称质量, 限幅 */
    float x_com;           /* m, 纵向质心偏移 (前为正) */
    float y_com;           /* m, 横向质心偏移 (左为正) */
    float pitch_trim;      /* rad, pitch 平衡点修正 */
    float swing_trim;      /* rad, 两腿共同摆角配平修正 */
    float leg_force_diff;  /* N, 左腿 +diff / 右腿 -diff */
    float confidence;      /* 0..1 */
    uint8_t valid;
    uint8_t initialized;

    /* 内部状态 */
    float residual_f;      /* 俯仰重力矩残差滤波 */
    float y_rate_f;        /* 横向载荷差滤波 */
    float mass_f;          /* 质量滤波 */
    float mass_meas_f;     /* 质量原始观测低通 */
    float mass_lambda;     /* 质量等效遗忘因子 */
    float x_lambda;        /* x_com 等效遗忘因子 */
    float y_lambda;        /* y_com 等效遗忘因子 */
    float last_x_com;
    float last_y_com;
    uint16_t valid_ticks;
} ComObserver_t;

void ComObserver_Init(ComObserver_t *o);
void ComObserver_Reset(ComObserver_t *o);
void ComObserver_Update(ComObserver_t *o, const ChassisState_t *state,
                        const JointState_t *joints,
                        const SupportForce_t *support,
                        const IMUState_t *imu,
                        float trust, float dt);

#endif /* CHASSIS_COM_OBSERVER_H */
