/**
 * @file chassis_estimate.c
 * @brief 1 kHz 传感器快照 + 估计层 + 上下文打包 (从 chassis.c 拆出)
 */
#include "chassis_estimate.h"

static void FillContextSensor(Chassis_t *c)
{
    int i;
    const JointState_t *j = &c->estimator.joints;

    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        c->ctx.sensor.leg_len[i] = j->leg[i].length;
        c->ctx.sensor.leg_swing[i] = j->leg[i].swing;
        c->ctx.sensor.leg_len_dot[i] = j->leg[i].length_dot;
        c->ctx.sensor.leg_swing_dot[i] = j->leg[i].swing_dot;
        c->ctx.sensor.joint_torque[i][0] = j->leg[i].tau_front;
        c->ctx.sensor.joint_torque[i][1] = j->leg[i].tau_rear;
    }
    for (i = 0; i < CHASSIS_WHEEL_NUM; i++)
    {
        c->ctx.sensor.wheel_speed[i] = c->estimator.odom.forward;
        c->ctx.sensor.wheel_current[i] = c->raw.wheel_current[i];
    }
    c->ctx.sensor.roll = c->raw.imu.roll;
    c->ctx.sensor.pitch = c->raw.imu.pitch;
    c->ctx.sensor.yaw = c->raw.imu.yaw;
    for (i = 0; i < 3; i++)
    {
        c->ctx.sensor.gyro[i] = c->raw.imu.gyro[i];
        c->ctx.sensor.accel[i] = c->raw.imu.accel_b[i];
    }
    c->ctx.sensor.imu_valid = c->raw.imu.valid;
    c->ctx.sensor.bus_voltage = c->raw.bus_voltage;
    c->ctx.sensor.supercap_energy_pct = c->raw.supercap_energy_pct;
    c->ctx.sensor.supercap_ready = c->raw.supercap_ready;
}

void ChassisEstimate_Update(Chassis_t *c, float dt)
{
    int k;
    uint8_t airborne;

    if (c == 0)
        return;
    SensorSnapshot_Update(&c->raw);

    /* 四关节全部重新上线: 清掉离线期间的假故障计数。
     * 离线时编码器全 0, 五连杆算出 421mm/-74° 假姿态, c1/c2/c_ot 会累计
     * 到几万, 恢复 MATURE 要等几分钟 (实测 49426 -> 4 分钟)。真实故障会在
     * 恢复后继续累计 (≥0.3s 才判 DANGEROUS), 不会被掩盖。
     * DM 控制模式的重新握手已由 dmmotor.c 在上线沿处理。 */
    {
        static uint8_t last_all_on;
        uint8_t all_on = 1U;
        for (k = 0; k < 4; k++)
        {
            if (!c->raw.leg_online[k])
                all_on = 0U;
        }
        if (all_on && !last_all_on)
        {
            c->fault.c1 = 0.0f;
            c->fault.c2 = 0.0f;
            c->fault.c_ot = 0.0f;
        }
        last_all_on = all_on;
    }

    /* airborne 只看状态机是否真的在飞行/跳跃。不能用接触检测的 need_flight:
     * 台架上车体被托住、腿没有支撑力, 会被误判成腾空, 速度 KF 会退化成纯
     * 加速度积分而漂移。 */
    airborne = (c->ctx.mode == CHASSIS_MODE_FLIGHT ||
                c->ctx.mode == CHASSIS_MODE_JUMP) ? 1U : 0U;
    ChassisEstimator_Update(&c->estimator, &c->raw, airborne,
                            CHASSIS_RECOVERY_FALL_SEQ && c->ctx.mode == CHASSIS_MODE_RECOVERY,
                            (c->ctx.mode == CHASSIS_MODE_MATURE &&
                             c->ctx.work_mode == CHASSIS_WORK_GYRO) ? 1U : 0U,
                            dt, &c->ctx.state);
    if (c->ctx.mode == CHASSIS_MODE_MATURE)
        ComObserver_Update(&c->estimator.com, &c->ctx.state, &c->estimator.joints,
                           &c->estimator.support, &c->raw.imu,
                           c->estimator.trust, dt);
    else
        ComObserver_Reset(&c->estimator.com);

    /* 腿长环的重力前馈需要腿相对世界系的夹角 = 摆角 + 车体俯仰 */
    c->leg_ctrl.body_pitch = c->ctx.state.theta_b;
    FillContextSensor(c);
}
