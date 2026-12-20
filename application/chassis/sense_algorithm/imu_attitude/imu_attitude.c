/**
 * @file imu_attitude.c
 * @brief INS(BMI088 + QuaternionEKF) 读取与加速度投影
 */
#include "imu_attitude.h"
#include "ins_task.h"
#include <math.h>

#define DEGTO_RAD 0.017453292519943295f
#define GRAVITY   9.81f

/* 车体绝对水平静止时的 IMU 姿态零位(实机标定, 20 次采样均值, std < 0.005°):
 *   INS.Roll  = +1.624°   (旧板)
 *   INS.Pitch = -3.230°   (旧板)
 *   换板后重标定(2026-12-06): Roll +0.705°, Pitch -4.388°
 * 扣除后车体水平时输出 pitch/roll 均为 0, 控制器的 level 参考才与物理水平面一致。
 * 重新标定: 车体水平静止, 读 INS.Roll/INS.Pitch 的均值, 替换下面两个常数。
 * 2026-12-20 安装重标定: 车体平行地面静止时 IMU 原始读数
 * imu_data.Roll=0.146790639°, imu_data.Pitch=-1.48422885°,
 * 直接作为安装零位扣除, 使水平时控制用 pitch/roll 为 0。 */
#define IMU_ROLL_ZERO_DEG  (0.146790639f)
#define IMU_PITCH_ZERO_DEG (-1.48422885f)
#define IMU_ROLL_ZERO_RAD  (IMU_ROLL_ZERO_DEG * DEGTO_RAD)
#define IMU_PITCH_ZERO_RAD (IMU_PITCH_ZERO_DEG * DEGTO_RAD)

static attitude_t *ins;
static float lever_arm[3] = {0.0f, 0.0f, 0.0f};

void IMUAttitude_Init(void)
{
    /* INS_Init 幂等: 已被 ChassisInit 初始化时直接返回实例 */
    ins = INS_Init();
}

void IMUAttitude_SetLeverArm(const float arm[3])
{
    if (arm == 0)
        return;
    lever_arm[0] = arm[0];
    lever_arm[1] = arm[1];
    lever_arm[2] = arm[2];
}

int IMUAttitude_Update(IMUState_t *out)
{
    float roll, pitch, raw_roll, raw_pitch, cp, sp, sr, cr;
    float ax, ay, az;
    int i;

    if (out == 0)
        return -1;
    if (ins == 0)
        IMUAttitude_Init();
    if (ins == 0)
        return -1;

    raw_roll = ins->Roll * DEGTO_RAD;
    raw_pitch = ins->Pitch * DEGTO_RAD;

    /* 对外输出扣除安装零位: 车体水平时 pitch/roll 为 0 */
    roll = raw_roll - IMU_ROLL_ZERO_RAD;
    pitch = raw_pitch - IMU_PITCH_ZERO_RAD;
    out->roll = roll;
    out->pitch = pitch;
    out->yaw = ins->Yaw * DEGTO_RAD;
    {
        const float *q = INS_GetQuaternion();
        float norm = q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3];
        float inv = (isfinite(norm) && norm > 1e-6f) ? 1.0f / sqrtf(norm) : 0.0f;
        float q0 = q[0]*inv, q1 = q[1]*inv, q2 = q[2]*inv, q3 = q[3]*inv;
        float gx = 2.0f*(q1*q3-q0*q2);
        float gy = 2.0f*(q0*q1+q2*q3);
        float gz = q0*q0-q1*q1-q2*q2+q3*q3;
        out->q[0] = q0; out->q[1] = q1; out->q[2] = q2; out->q[3] = q3;
        out->up_b[0] = gx; out->up_b[1] = gy; out->up_b[2] = gz;
        out->tilt_valid = (inv > 0.0f) && isfinite(gx) && isfinite(gy) && isfinite(gz) &&
            gx*gx+gz*gz > 0.01f && gy*gy+gz*gz > 0.01f;
    }

    for (i = 0; i < 3; i++)
    {
        out->gyro[i] = ins->Gyro[i];
        /* 杆臂当前为 0: 安装点即质心, 无需 a + α×d + ω×(ω×d) 修正 */
        out->accel_b[i] = ins->Accel[i];
    }

    /* 加速度投影必须用 IMU 原始姿态: 零位是安装角, 若用扣除后的角度去重力,
     * 会残留 g·sin(安装角) ≈ 0.55 m/s^2 的静态前向加速度偏置 */
    cp = cosf(raw_pitch);
    sp = sinf(raw_pitch);
    sr = sinf(raw_roll);
    cr = cosf(raw_roll);
    ax = out->accel_b[0];
    ay = out->accel_b[1];
    az = out->accel_b[2];

    /* PDF 式 (79)-(80): 机体系 -> 近世界系, 并去掉重力 */
    out->accel_n[0] = cp * ax + sp * sr * ay + sp * cr * az;
    out->accel_n[2] = -sp * ax + cp * sr * ay + cp * cr * az - GRAVITY;
    /* 侧向加速度不在平面模型内, 保留原始 y 分量供调试 */
    out->accel_n[1] = cr * ay - sr * az;

    out->valid = (isfinite(out->roll) && isfinite(out->pitch) &&
                  isfinite(out->yaw) && isfinite(out->accel_n[0]) &&
                  isfinite(out->accel_n[2])) ? 1U : 0U;
    return out->valid ? 0 : -1;
}
