/**
 * @file sensor_snapshot.h
 * @brief 原始传感器快照: DM 编码器/速度/力矩、M3508 轮速/电流、IMU、超电
 *
 * 说明:
 *   - DM 电机实例顺序 [ID1, ID2, ID3, ID4];
 *   - M3508 顺序 [LEFT(ID1), RIGHT(ID2)];
 *   - 轮速换算为输出轴 rad/s, 方向符号由 wheel_odometry 统一处理;
 *   - INS(BMI088 + QuaternionEKF) 为主, DM-IMU 为备;
 *   - 安装偏移全部为 0。
 */
#ifndef CHASSIS_SENSOR_SNAPSHOT_H
#define CHASSIS_SENSOR_SNAPSHOT_H

#include "chassis_def.h"
#include "imu_attitude.h"

typedef struct
{
    void *leg_motors[4];    /* DMMotorInstance* [ID1, ID2, ID3, ID4] */
    void *wheel_motors[2];  /* DJIMotorInstance* [LEFT, RIGHT] */
} SensorSnapshotConfig_t;

typedef struct
{
    float e_id[4];        /* DM 原始编码器角 rad */
    float e_rate_id[4];   /* DM 编码器角速度 rad/s */
    float tau_id[4];      /* DM 反馈力矩 N·m */
    uint8_t leg_online[4];

    float wheel_omega[2]; /* M3508 输出轴角速度 rad/s (未乘方向符号) */
    float wheel_current[2];
    uint8_t wheel_online[2];

    IMUState_t imu;

    float bus_voltage;        /* V */
    float supercap_energy_pct;
    uint8_t supercap_ready;

    uint32_t timestamp_ms;
} SensorRaw_t;

void SensorSnapshot_Init(const SensorSnapshotConfig_t *config);
void SensorSnapshot_Update(SensorRaw_t *out);

/* Power FSM readiness: six motor Daemon snapshots plus existing IMU validity.
 * No extra offline debounce; INS has no additional Daemon. */
uint8_t SensorSnapshot_PowerReady(const SensorRaw_t *snapshot);

#endif /* CHASSIS_SENSOR_SNAPSHOT_H */
