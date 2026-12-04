/**
 * @file wheel_odometry.h
 * @brief 轮速补偿 + 腿末端速度
 *
 * 坐标约定: x 前, y 左, z 上。
 * 轮距: 0.4084 m (MJCF), 半轮距 0.2042 m。
 * 轮子前向符号: 左轮 -1, 右轮 +1 (ZZU 推车实测)。
 *
 * 算法来自 PDF 10.2 与 ZZU slip_odometry 的 slip_project:
 *   轮心相对髋: x = -l sinθ, z = -l cosθ
 *   加上机体旋转速度, 再投影到近世界系前向, 最后加轮子滚动 R_w*(ω - pitch_rate)。
 */
#ifndef CHASSIS_WHEEL_ODOMETRY_H
#define CHASSIS_WHEEL_ODOMETRY_H

#include "chassis_def.h"
#include "joint_state.h"
#include "imu_attitude.h"

/* 轮子前向方向符号: ZZU 推车实测 左轮 -1, 右轮 +1 */
#define WHEEL_DIR_SIGN_LEFT  (-1.0f)
#define WHEEL_DIR_SIGN_RIGHT ( 1.0f)

typedef struct
{
    float wheel_radius;       /* R_w, m */
    float half_track;         /* R_l, m */
    float wheel_dir_sign[2];  /* [0]=LEFT, [1]=RIGHT */
    float com_height;         /* h_c, m, 腿末端速度的俯仰项 */
} WheelOdometryConfig_t;

typedef struct
{
    float left;        /* 左轮换算的机体前向速度 m/s, 前向为正 */
    float right;       /* 右轮 */
    float forward;     /* 0.5*(left+right) */
    float ax;          /* IMU 近世界系前向加速度 m/s^2 */
    float ay;          /* IMU 近世界系横向加速度 m/s^2 */
    float lateral;     /* 横向参考, 平面模型置 0 */
    float leg_end[2];  /* 腿末端前向速度 m/s [LEFT, RIGHT] */
    float leg_end_acc[2]; /* 腿末端加速度 m/s^2 (差分低通) */
    uint8_t valid;
} WheelOdometry_t;

void WheelOdometry_Init(void);
void WheelOdometry_Reset(void);

/**
 * @param joints      joint_state 输出
 * @param wheel_omega 左右轮输出轴角速度 rad/s (前向为正, 未乘方向符号)
 * @param imu         IMU 状态
 * @param dt          采样周期 s
 */
void WheelOdometry_Update(const JointState_t *joints, const float wheel_omega[2],
                          const IMUState_t *imu, float dt, WheelOdometry_t *out);

#endif /* CHASSIS_WHEEL_ODOMETRY_H */
