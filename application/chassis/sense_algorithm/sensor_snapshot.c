/**
 * @file sensor_snapshot.c
 * @brief 原始传感器采集
 */
#include "sensor_snapshot.h"
#include "dmmotor.h"
#include "dji_motor.h"
#include "dmimu.h"
#include "daemon.h"
#include "bsp_dwt.h"
#include "CAN_supercap_communication.h"
#include <math.h>
#include <string.h>

#define DEG2RAD 0.017453292519943295f
#define GRAVITY 9.81f

static SensorSnapshotConfig_t cfg;
static uint8_t initialized;

static void project_accel(IMUState_t *imu)
{
    float cp = cosf(imu->pitch);
    float sp = sinf(imu->pitch);
    float sr = sinf(imu->roll);
    float cr = cosf(imu->roll);
    float ax = imu->accel_b[0];
    float ay = imu->accel_b[1];
    float az = imu->accel_b[2];

    imu->accel_n[0] = cp * ax + sp * sr * ay + sp * cr * az;
    imu->accel_n[1] = cr * ay - sr * az;
    imu->accel_n[2] = -sp * ax + cp * sr * ay + cp * cr * az - GRAVITY;
}

void SensorSnapshot_Init(const SensorSnapshotConfig_t *config)
{
    if (config != 0)
        cfg = *config;
    else
        memset(&cfg, 0, sizeof(cfg));
    initialized = 1U;
}

static int dmimu_backup(IMUState_t *imu)
{
    DMIMU_Sample_s sample;
    if (DMIMU_Read(&sample) != 0 || !sample.online)
        return -1;

    imu->roll = sample.euler[0] * DEG2RAD;
    imu->pitch = sample.euler[1] * DEG2RAD;
    imu->yaw = sample.euler[2] * DEG2RAD;
    imu->gyro[0] = sample.gyro[0];
    imu->gyro[1] = sample.gyro[1];
    imu->gyro[2] = sample.gyro[2];
    imu->accel_b[0] = sample.accel[0];
    imu->accel_b[1] = sample.accel[1];
    imu->accel_b[2] = sample.accel[2];
    project_accel(imu);
    imu->valid = 1U;
    return 0;
}

void SensorSnapshot_Update(SensorRaw_t *out)
{
    /* 注意: DM 驱动用 HAL_GetTick() 打时间戳。初始化阶段中断关闭了十几秒
     * (BMI088 标定), HAL tick 会落后 DWT 时间几秒, 这里必须用同一个时基,
     * 否则反馈永远被判超时, leg_online 恒为 0, 估计层永远不会有效。 */
    uint32_t now_ms = HAL_GetTick();
    int i;

    if (out == 0)
        return;
    if (!initialized)
        SensorSnapshot_Init(0);

    memset(out, 0, sizeof(*out));
    out->timestamp_ms = now_ms;

    /* DM 腿部编码器/速度/力矩, ID1..ID4 */
    for (i = 0; i < 4; i++)
    {
        DMMotorInstance *motor = (DMMotorInstance *)cfg.leg_motors[i];
        if (motor != 0 && motor->feedback_online && motor->feedback_count != 0U &&
            (now_ms - motor->last_feedback_ms) <= DM_MOTOR_FEEDBACK_TIMEOUT_MS)
        {
            out->e_id[i] = motor->measure.position;
            out->e_rate_id[i] = motor->measure.velocity;
            out->tau_id[i] = motor->measure.torque;
            out->leg_online[i] = 1U;
        }
    }

    /* M3508 轮速: 转子 deg/s -> 输出轴 rad/s; 力矩: 电流 -> 输出轴 N·m */
    for (i = 0; i < 2; i++)
    {
        DJIMotorInstance *motor = (DJIMotorInstance *)cfg.wheel_motors[i];
        if (motor != 0 && motor->daemon != 0 && DaemonIsOnline(motor->daemon))
        {
            float ratio = DJIMotorOutputReductionRatio(motor);
            if (ratio < 1.0e-3f)
                ratio = 1.0f;
            out->wheel_omega[i] = motor->measure.speed_aps * DEG2RAD / ratio;
            out->wheel_current[i] = motor->measure.real_current;
            out->wheel_online[i] = 1U;
        }
    }

    /* IMU: INS 为主, DM-IMU 为备 */
    out->imu.valid = 0U;
    if (IMUAttitude_Update(&out->imu) != 0)
    {
        if (dmimu_backup(&out->imu) != 0)
            out->imu.valid = 0U;
    }

    /* 超电 */
    out->bus_voltage = get_battery_voltage_from_supercap();
    out->supercap_energy_pct = (float)get_supercap_energy();
    out->supercap_ready = get_supercap_online_state();
}
