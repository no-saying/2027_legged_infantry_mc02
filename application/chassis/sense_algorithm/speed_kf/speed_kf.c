/**
 * @file speed_kf.c
 * @brief 二维速度/加速度零偏卡尔曼滤波 (来自 ZZU slip_odometry vel_kf.c)
 */
#include "speed_kf.h"
#include <math.h>

#define SPEED_KF_Q_V    0.30f    /* 速度过程噪声 (m/s)^2/s */
#define SPEED_KF_Q_BA   1.0e-4f  /* 零偏过程噪声 (m/s^2)^2/s */
#define SPEED_KF_R0     0.010f   /* trust=1 时轮速量测噪声 (m/s)^2 */
#define SPEED_KF_P0_V   1.0f
#define SPEED_KF_P0_BA  1.0e-2f
#define SPEED_KF_V_MAX  5.0f

void SpeedKF_Init(SpeedKF_t *kf)
{
    if (kf == 0)
        return;
    kf->v = 0.0f;
    kf->bias = 0.0f;
    kf->p00 = SPEED_KF_P0_V;
    kf->p01 = 0.0f;
    kf->p11 = SPEED_KF_P0_BA;
    kf->initialized = 1U;
}

void SpeedKF_Reset(SpeedKF_t *kf)
{
    SpeedKF_Init(kf);
}

void SpeedKF_SetVelocity(SpeedKF_t *kf, float velocity)
{
    if (kf != 0 && isfinite(velocity))
        kf->v = velocity;
}

float SpeedKF_Velocity(const SpeedKF_t *kf)
{
    return (kf != 0) ? kf->v : 0.0f;
}

float SpeedKF_Bias(const SpeedKF_t *kf)
{
    return (kf != 0) ? kf->bias : 0.0f;
}

float SpeedKF_Step(SpeedKF_t *kf, float a_imu, float v_wheel, float trust,
                   uint8_t airborne, float dt)
{
    float v, p00, p01, p11;

    if (kf == 0)
        return 0.0f;
    if (!kf->initialized)
        SpeedKF_Init(kf);
    if (!isfinite(a_imu))
        a_imu = 0.0f;
    if (!isfinite(v_wheel))
        v_wheel = kf->v;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.1f)
        dt = 0.001f;
    if (trust < 0.0f)
        trust = 0.0f;
    if (trust > 1.0f)
        trust = 1.0f;

    /* 预测: A=[[1,-dt],[0,1]], Q=diag(q_v*dt, q_ba*dt) */
    v = kf->v + (a_imu - kf->bias) * dt;
    p00 = kf->p00 - 2.0f * dt * kf->p01 + dt * dt * kf->p11 + SPEED_KF_Q_V * dt;
    p01 = kf->p01 - dt * kf->p11;
    p11 = kf->p11 + SPEED_KF_Q_BA * dt;

    /* 观测更新: H=[1,0], R=R0/trust */
    if (!airborne && trust > 0.001f)
    {
        float r = SPEED_KF_R0 / trust;
        float s = p00 + r;
        float k0 = p00 / s;
        float k1 = p01 / s;
        float innov = v_wheel - v;

        v += k0 * innov;
        kf->bias += k1 * innov;

        {
            float np00 = (1.0f - k0) * p00;
            float np01 = (1.0f - k0) * p01;
            float np11 = p11 - k1 * p01;
            p00 = np00;
            p01 = np01;
            p11 = np11;
        }
    }

    if (p11 < 1.0e-8f)
        p11 = 1.0e-8f;
    if (v > SPEED_KF_V_MAX)
        v = SPEED_KF_V_MAX;
    if (v < -SPEED_KF_V_MAX)
        v = -SPEED_KF_V_MAX;
    if (!isfinite(kf->bias))
        kf->bias = 0.0f;

    kf->v = v;
    kf->p00 = p00;
    kf->p01 = p01;
    kf->p11 = p11;
    return kf->v;
}
