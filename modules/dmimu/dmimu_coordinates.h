#ifndef DMIMU_COORDINATES_H
#define DMIMU_COORDINATES_H
#include <math.h>

/* DM-IMU 安装方向 (2026-12-02 实车验证: 手动抬前 -> pitch 为负, 压左侧 -> roll 为负)。
 * IMU XYZ 与机体 前/左/上 一致, 因此这里不做轴向交换。
 * 欧拉角输入为 ZYX RPY, 单位度; 陀螺为 rad/s; 加速度已是 m/s^2。 */
static inline void DMIMU_VectorToRobot(const float input[3], float output[3])
{
    output[0] = input[0];
    output[1] = input[1];
    output[2] = input[2];
}

static inline int DMIMU_AttitudeToRobot(const float euler_deg[3], float rpy[3])
{
    const double d2r = 0.017453292519943295;
    const double roll = euler_deg[0] * d2r;
    const double pitch = euler_deg[1] * d2r;
    const double yaw = euler_deg[2] * d2r;
    if (!isfinite(roll) || !isfinite(pitch) || !isfinite(yaw))
        return 0;
    rpy[0] = (float)roll;
    rpy[1] = (float)pitch;
    rpy[2] = (float)yaw;
    return 1;
}

/* 由体轴角速度求 ZYX 欧拉角角速度 */
static inline int DMIMU_RobotEulerRate(const float rpy[3], const float gyro[3],
                                       double rate[3])
{
    const double roll = rpy[0], pitch = rpy[1];
    const double sr = sin(roll), cr = cos(roll);
    const double sp = sin(pitch), cp = cos(pitch);
    if (cp < 1e-6 || !isfinite(cp)) return 0;
    rate[2] = (sr * gyro[1] + cr * gyro[2]) / cp;
    rate[1] = cr * gyro[1] - sr * gyro[2];
    rate[0] = gyro[0] + sp * rate[2];
    return isfinite(rate[0]) && isfinite(rate[1]) && isfinite(rate[2]);
}
#endif
