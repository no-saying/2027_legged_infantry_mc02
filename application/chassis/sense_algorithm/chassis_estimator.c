/**
 * @file chassis_estimator.c
 * @brief 十维状态估计总装
 */
#include "chassis_estimator.h"
#include <math.h>
#include <string.h>

void ChassisEstimator_Init(ChassisEstimator_t *est)
{
    if (est == 0)
        return;
    memset(est, 0, sizeof(*est));
    JointState_Init();
    WheelOdometry_Init();
    SlipObserver_Reset(&est->slip);
    SpeedKF_Init(&est->kf);
    est->valid = 0U;
    est->initialized = 1U;
}

void ChassisEstimator_Reset(ChassisEstimator_t *est)
{
    if (est == 0)
        return;
    SlipObserver_Reset(&est->slip);
    SpeedKF_Reset(&est->kf);
    WheelOdometry_Reset();
    est->position = 0.0f;
    est->trust = 0.0f;
    est->valid = 0U;
}

float ChassisEstimator_Trust(const ChassisEstimator_t *est)
{
    return (est != 0) ? est->trust : 0.0f;
}

int ChassisEstimator_Update(ChassisEstimator_t *est, const SensorRaw_t *raw,
                            uint8_t airborne, uint8_t rotary, float dt, ChassisState_t *state)
{
    float trust;
    float v;
    int i;

    if (est == 0 || raw == 0 || state == 0)
        return -1;
    if (!est->initialized)
        ChassisEstimator_Init(est);
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;

    /* 1. 关节 -> 虚拟腿 */
    if (rotary)
    {
        uint8_t fresh = raw->leg_online[0] && raw->leg_online[1] &&
                        raw->leg_online[2] && raw->leg_online[3];
        if (!est->rotary_active)
            JointRotationTracker_Reset(&est->rotary_tracker);
        est->rotary_active = 1U;
        if (JointState_UpdateRotary(raw->e_id, raw->e_rate_id, raw->tau_id,
                                    fresh, &est->rotary_tracker, &est->joints) != 0)
        {
            est->valid = 0U;
            return -1;
        }
    }
    else
    {
        est->rotary_active = 0U;
        JointState_Update(raw->e_id, raw->e_rate_id, raw->tau_id, &est->joints);
    }

    /* 2. 轮速补偿 */
    WheelOdometry_Update(&est->joints, raw->wheel_omega, &raw->imu, dt, &est->odom);

    /* 3. 支持力 */
    SupportForce_Update(&est->joints, &est->support);

    /* 4. 滑移信任 */
    SlipObserver_Step(&est->slip, est->odom.left, est->odom.right,
                      est->odom.ax, est->odom.ay, raw->imu.yaw,
                      est->odom.lateral, est->odom.valid, dt);
    trust = SlipObserver_Trust(&est->slip);
    est->trust = trust;

    /* 5. 速度 KF */
    v = SpeedKF_Step(&est->kf, est->odom.ax, est->odom.forward, trust,
                     airborne, dt);

    /* 静止锚定: 两轮长时间不转 <=> 地面速度必为 0。没有这一步, 加速度计零偏
     * 会积分出几 m/s 的假速度, 进而触发异常检测 DANGEROUS 卡在 DEAD。 */
    {
        static float still_time;
        if (!airborne && fabsf(est->odom.left) < 0.05f &&
            fabsf(est->odom.right) < 0.05f)
            still_time += dt;
        else
            still_time = 0.0f;
        if (still_time > 0.2f)
        {
            SpeedKF_SetVelocity(&est->kf, 0.0f);
            v = 0.0f;
        }
    }

    /* 6. 位置积分 (Dead 复位由状态机调用 Reset) */
    if (!airborne)
        est->position += v * dt;

    /* 7. 十维状态 */
    state->s = est->position;
    state->s_dot = v;
    state->phi = raw->imu.yaw;
    state->phi_dot = raw->imu.gyro[2];
    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        state->theta_l[i] = est->joints.leg[i].swing;
        state->theta_l_dot[i] = est->joints.leg[i].swing_dot;
    }
    /* IMU 显示约定是低头为正, 而 PDF 模型内部 θ_b 抬头为正, 给模型取反 */
    state->theta_b = -raw->imu.pitch;
    /* 与模型 θ_b 同号 */
    state->theta_b_dot = -raw->imu.gyro[1];

    /* 8. 有效性 */
    est->valid = (raw->imu.valid &&
                  raw->leg_online[0] && raw->leg_online[1] &&
                  raw->leg_online[2] && raw->leg_online[3]) ? 1U : 0U;
    if (!est->valid)
        return -1;

    if (!isfinite(state->s) || !isfinite(state->s_dot) ||
        !isfinite(state->phi) || !isfinite(state->theta_b))
        return -1;
    return 0;
}
