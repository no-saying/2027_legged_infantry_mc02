/**
 * @file slip_observer.h
 * @brief 轮速/惯性速度一致性观测, 输出轮速信任 trust (移植 ZZU slip_observer.h)
 *
 * 输入 left/right 是已经做过腿/俯仰补偿的轮心前向速度(m/s, 前向为正),
 * ax/ay 是 IMU 投影到近世界系的加速度(m/s^2), yaw 为航向角(rad)。
 */
#ifndef CHASSIS_SLIP_OBSERVER_H
#define CHASSIS_SLIP_OBSERVER_H

#include <stdint.h>

/* ---- ZZU 阈值 (config_safety.h) ---- */
#define SIMPLE_SLIP_V_ENTER        0.22f
#define SIMPLE_SLIP_A_ENTER        1.5f
#define SIMPLE_SLIP_YAW_V_ENTER    0.22f
#define SIMPLE_SLIP_ENTER_T        0.030f
#define SIMPLE_SLIP_WHEEL_V_ENTER  0.32f
#define SIMPLE_SLIP_FAST_V         0.70f
#define SIMPLE_SLIP_FAST_T         0.008f
#define SIMPLE_SLIP_EXIT_T         0.150f
#define SIMPLE_SLIP_IMU_HORIZON    0.60f

#define WHEEL_OBSTACLE_V_ENTER     0.22f /* 慢速压小弹丸: 单轮失配降低门限 */
#define WHEEL_OBSTACLE_V_EXIT      0.10f
#define WHEEL_OBSTACLE_V_MIN       0.06f
#define WHEEL_OBSTACLE_A_ENTER     4.0f
#define WHEEL_OBSTACLE_ENTER_T     0.010f
#define WHEEL_OBSTACLE_EXIT_T      0.150f

typedef struct
{
    float error;
    float acceleration_error;
    float enter_t;
    float exit_t;
    float score;
    float trust;
    int ready;
    int raw;
    int active;
    int valid;
} WheelMismatch;

typedef struct
{
    float vx, vy, ax, ay;
    float left, right;
    float enter_t, exit_t, age, warmup_t;
    float linear_enter_t, linear_exit_t;
    float error_slow, grip_t;
    float velocity_error, yaw_error;
    int ready, active, raw, linear_active;
    WheelMismatch wheel[2];
} SlipObserver;

void SlipObserver_Reset(SlipObserver *s);

/**
 * @return 惯性速度的前向分量估计 (m/s), 前向为正
 */
float SlipObserver_Step(SlipObserver *s, float left, float right,
                        float ax, float ay, float yaw, float lateral_ref,
                        int valid, float dt);

/* 取左右轮信任的较小值; 腾空/无效时为 0 */
float SlipObserver_Trust(const SlipObserver *s);

/* 按每轮滑移权重融合左右轮换算速度(前向速度):
 * active 轮权重清零; raw/失配轮权重随 trust 衰减; 单轮打滑时自动只用健康轮。
 * trust_out 为融合观测的有效信任(0..1), 供 SpeedKF 设置观测噪声。 */
float SlipObserver_CompensatedWheelSpeed(const SlipObserver *s,
                                         float left, float right,
                                         float *trust_out);

#endif /* CHASSIS_SLIP_OBSERVER_H */
