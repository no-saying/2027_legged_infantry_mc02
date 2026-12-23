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
    ComObserver_Init(&est->com);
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
    ComObserver_Reset(&est->com);
    est->position = 0.0f;
    est->trust = 0.0f;
    est->still_time = 0.0f;
    est->valid = 0U;
}

float ChassisEstimator_Trust(const ChassisEstimator_t *est)
{
    return (est != 0) ? est->trust : 0.0f;
}

void ChassisEstimator_RebasePosition(ChassisEstimator_t *est, ChassisCtx_t *ctx)
{
    if (est != 0) est->position = 0.0f;
    if (ctx != 0) ctx->state.s = 0.0f;
}

void ChassisEstimator_RecoveryReturn(ChassisEstimator_t *est, ChassisCtx_t *ctx)
{
    float speed;
    int i;
    if (est == 0 || ctx == 0)
        return;

    /* Keep the final valid wheel-odometry speed across the coordinate/history
     * reset so MATURE's first LQR samples can brake immediately. */
    speed = isfinite(ctx->state.s_dot) ? ctx->state.s_dot : 0.0f;
    if (est->odom.valid && isfinite(est->odom.forward))
        speed = est->odom.forward;
    if (speed > 2.0f) speed = 2.0f;
    if (speed < -2.0f) speed = -2.0f;

    SlipObserver_Reset(&est->slip);
    SpeedKF_Reset(&est->kf);
    SpeedKF_SetVelocity(&est->kf, speed);
    WheelOdometry_Reset();
    ComObserver_Reset(&est->com);
    memset(&est->odom, 0, sizeof(est->odom));
    est->position = est->trust = 0.0f;
    est->still_time = 0.0f;
    ctx->state.s = 0.0f;
    ctx->state.s_dot = speed;
    ctx->ref.position_ref = ctx->ref.speed_ref = 0.0f;
    ctx->command.speed = ctx->command.yaw_rate = 0.0f;
    for (i = 0; i < CHASSIS_WHEEL_NUM; ++i)
        ctx->sensor.wheel_speed[i] = speed;
    /* Physical encoders/IMU are not reset. Position is rebased, while the
     * measured speed seed remains available through the same-tick MATURE init. */
}

int ChassisEstimator_Update(ChassisEstimator_t *est, const SensorRaw_t *raw,
                            uint8_t airborne, uint8_t rotary, uint8_t gyro_mode,
                            float dt, ChassisState_t *state)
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

    /* 3. 支持力 (世界系腿角需要车体俯仰: 模型 theta_b = -IMU pitch) */
    SupportForce_Update(&est->joints, -raw->imu.pitch, &est->support);

    /* 4. 滑移信任与逐轮轮速补偿 */
    if (gyro_mode)
    {
        /* 小陀螺原地自转时左右轮天然反向, 旋转加减速会被
         * SlipObserver 的轮速变化率/加速度判据误判为打滑; 一旦信任度
         * 被压低, SpeedKF 会丢掉轮速观测并漂出一个假平移速度, LQR
         * 再给轮子加平移修正, 表现就是自转发飘/偏心。小陀螺强制
         * 信任轮速, 只做左右轮平均作为平移速度观测。 */
        SlipObserver_Reset(&est->slip);
        trust = 1.0f;
        est->trust = trust;
        {
            float wheel_obs = 0.5f * (est->odom.left + est->odom.right);
            float obs_trust = est->odom.valid ? 1.0f : 0.0f;
            if (!est->odom.valid)
                wheel_obs = 0.0f;
            v = SpeedKF_Step(&est->kf, est->odom.ax, wheel_obs, obs_trust,
                             airborne, dt);
        }
    }
    else
    {
        (void)SlipObserver_Step(&est->slip, est->odom.left, est->odom.right,
                                est->odom.ax, est->odom.ay, raw->imu.yaw,
                                est->odom.lateral, est->odom.valid, dt);
        trust = SlipObserver_Trust(&est->slip);
        est->trust = trust;
        {
            float obs_trust = 0.0f;
            float wheel_obs = SlipObserver_CompensatedWheelSpeed(
                &est->slip, est->odom.left, est->odom.right, &obs_trust);
            if (!est->odom.valid)
            {
                obs_trust = 0.0f;
                wheel_obs = 0.0f;
            }
            /* 单轮打滑: 用健康轮的换算速度作为观测, 不再把左右轮简单平均;
             * 双轮都判打滑时 obs_trust=0, SpeedKF 退化为 IMU 加速度预测。 */
            v = SpeedKF_Step(&est->kf, est->odom.ax, wheel_obs, obs_trust,
                             airborne, dt);
        }
    }

    /* 静止锚定: 两轮长时间不转 <=> 地面速度必为 0。没有这一步, 加速度计零偏
     * 会积分出几 m/s 的假速度, 进而触发异常检测 DANGEROUS 卡在 DEAD。 */
    {
        if (!airborne && fabsf(est->odom.left) < 0.05f &&
            fabsf(est->odom.right) < 0.05f)
            est->still_time += dt;
        else
            est->still_time = 0.0f;
        if (est->still_time > 0.2f)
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
