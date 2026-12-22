/**
 * @file chassis_estimator.h
 * @brief 估计层总装: 原始快照 -> 关节/轮速/滑移/KF/支持力 -> 十维状态
 *
 * 1 kHz 调用。检测层(200 Hz)通过 airborne 参数和后续 contact/fault 结果接入。
 */
#ifndef CHASSIS_ESTIMATOR_H
#define CHASSIS_ESTIMATOR_H

#include "chassis_def.h"
#include "sensor_snapshot.h"
#include "joint_state.h"
#include "wheel_odometry.h"
#include "slip_observer.h"
#include "speed_kf.h"
#include "support_force.h"
#include "com_observer.h"

typedef struct
{
    JointState_t joints;
    WheelOdometry_t odom;
    SlipObserver slip;
    SpeedKF_t kf;
    SupportForce_t support;
    ComObserver_t com;    /* 在线质心/质量辨识 */
    float position;       /* s, m */
    float trust;          /* 当前轮速信任 */
    float still_time;     /* 静止锚定计时，Return/Reset 一并清零 */
    JointRotationTracker rotary_tracker;
    uint8_t rotary_active;
    uint8_t valid;
    uint8_t initialized;
} ChassisEstimator_t;

void ChassisEstimator_Init(ChassisEstimator_t *est);
void ChassisEstimator_Reset(ChassisEstimator_t *est);

/* Mature Init: new longitudinal origin, retaining measured velocity/KF. */
void ChassisEstimator_RebasePosition(ChassisEstimator_t *est, ChassisCtx_t *ctx);

/* Recovery Return: rebase longitudinal motion, reset speed KF/history, but
 * retain joint coordinates, attitude, contact and current output validity. */
void ChassisEstimator_RecoveryReturn(ChassisEstimator_t *est, ChassisCtx_t *ctx);

/**
 * @param airborne 1 = 腾空(检测层给出; 暂由调用方传 0)
 * @return 0 成功, -1 数据非法
 */
int ChassisEstimator_Update(ChassisEstimator_t *est, const SensorRaw_t *raw,
                            uint8_t airborne, uint8_t rotary, uint8_t gyro_mode,
                            float dt, ChassisState_t *state);

/* 最近一次滑移信任 (给 KF/控制使用) */
float ChassisEstimator_Trust(const ChassisEstimator_t *est);

#endif /* CHASSIS_ESTIMATOR_H */
