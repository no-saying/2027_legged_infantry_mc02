/**
 * @file swing_feedforward.h
 * @brief 摆腿前馈 + 高度调度 (文档 8 / 15.2 / 15.5)
 *
 * 输入指令加速度 a_cmd, 输出腿摆角前馈 (theta_ffd, theta_ffd_dot):
 *   几何上限 -> 需求门控 -> 腿长 LUT 增益 -> 一阶滤波 + 解析微分。
 * 同时提供随竖直高度调度的加速度/速度上限 (15.5)。
 * 竖直高度 h = l*cosθ 与起身阶段 h_ref 的定义一致。
 */
#ifndef CHASSIS_SWING_FEEDFORWARD_H
#define CHASSIS_SWING_FEEDFORWARD_H

#include "chassis_def.h"
#include <stdint.h>

typedef struct
{
    float prev_speed;
    float theta_ffd;
    float theta_ffd_dot;
    float gate;
    uint8_t initialized;
} SwingFeedforward_t;

void SwingFeedforward_Reset(SwingFeedforward_t *ff);

/* 15.5: 随高度调度的加速度上限 (m/s^2), reducing=1 时用减速上限 */
float SwingFeedforward_AccelLimit(float h, uint8_t reducing);
/* 15.5: 随高度调度的速度上限 (m/s) */
float SwingFeedforward_SpeedLimit(float h);

/* 速度/加速度为轨迹状态；同时约束加速度和加加速度，前后方向对称。 */
void SwingFeedforward_ShapeSpeed(float target, float speed_meas, float h, float dt,
                                 float *speed, float *acceleration);

/* 每拍更新; speed_cmd 为整形后的速度参考, speed_meas 为实测速度,
 * h 为平均竖直高度 (m)。输出摆角前馈及角速度前馈。 */
void SwingFeedforward_Update(SwingFeedforward_t *ff, float speed_cmd,
                             float speed_meas, float h, float dt,
                             float *theta_ffd, float *theta_ffd_dot);

#endif /* CHASSIS_SWING_FEEDFORWARD_H */
