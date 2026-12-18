/**
 * @file speed_kf.h
 * @brief 底盘纵向速度卡尔曼滤波 [v, a, bias] (移植 ZZU vel_kf.c)
 *
 * 状态: x = [v, a_bias]^T (a 为真实加速度, 由 a_imu - bias 得到)
 * 观测: 轮速 v_wheel (trust 缩放 R) 与 IMU 投影加速度
 * 腾空: 不更新轮速观测, 纯惯性递推
 */
#ifndef CHASSIS_SPEED_KF_H
#define CHASSIS_SPEED_KF_H

#include <stdint.h>

typedef struct
{
    float v;      /* 速度估计 m/s */
    float bias;   /* 加速度零偏 m/s^2 */
    float p00;
    float p01;
    float p11;
    uint8_t initialized;
} SpeedKF_t;

void SpeedKF_Init(SpeedKF_t *kf);
void SpeedKF_Reset(SpeedKF_t *kf);
void SpeedKF_SetVelocity(SpeedKF_t *kf, float velocity);

/**
 * @param a_imu    IMU 投影到前向的加速度 m/s^2
 * @param v_wheel  轮速换算的机体速度 m/s
 * @param trust    轮速信任 0~1 (滑移时降低)
 * @param airborne 1 = 腾空, 不采信轮速
 * @param dt       采样周期 s
 * @return 速度估计 m/s
 */
float SpeedKF_Step(SpeedKF_t *kf, float a_imu, float v_wheel, float trust,
                   uint8_t airborne, float dt);

float SpeedKF_Velocity(const SpeedKF_t *kf);
float SpeedKF_Bias(const SpeedKF_t *kf);

#endif /* CHASSIS_SPEED_KF_H */
