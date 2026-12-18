/**
 * @file imu_attitude.h
 * @brief IMU 状态读取: 直接使用 INS(QuaternionEKF) 的 BMI088 结果
 *
 * 说明:
 *   - BMI088 的姿态已在 modules/imu/ins_task.c 中用 QuaternionEKF 解算,
 *     本模块不再重复做 Mahony/EKF;
 *   - INS 输出: Roll/Pitch/Yaw(度), Gyro(rad/s), Accel(m/s^2, 机体系);
 *   - 安装偏移(杆臂)当前为 0, 后续可调用 IMUAttitude_SetLeverArm() 填入;
 *   - DM-IMU 备份源尚未接入(TODO), 当前只读取 INS。
 */
#ifndef CHASSIS_IMU_ATTITUDE_H
#define CHASSIS_IMU_ATTITUDE_H

#include <stdint.h>

typedef struct
{
    float roll;      /* rad */
    float pitch;     /* rad */
    float yaw;       /* rad */
    float gyro[3];   /* rad/s, 机体系 */
    float accel_b[3];/* m/s^2, 机体系(已做杆臂补偿) */
    float q[4];      /* 单位四元数 (w,x,y,z), 不受欧拉角奇异影响 */
    float up_b[3];   /* 世界系竖直向上在机体系的投影 = R^T*[0,0,1] */
    float accel_n[3];/* m/s^2, 近世界系(已去重力) */
    uint8_t tilt_valid; /* 两个重力投影角远离其奇异方向 */
    uint8_t valid;
} IMUState_t;

void IMUAttitude_Init(void);

/* 安装偏移(机体系, 单位 m), 默认 0 */
void IMUAttitude_SetLeverArm(const float lever_arm[3]);

/**
 * @brief 读取当前 INS 状态并做加速度投影
 * @return 0 成功, -1 INS 未就绪/数据非法
 */
int IMUAttitude_Update(IMUState_t *out);

#endif /* CHASSIS_IMU_ATTITUDE_H */
