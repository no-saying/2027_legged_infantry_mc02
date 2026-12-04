/**
 * @file imu_attitude.c
 * @brief INS(BMI088 + QuaternionEKF) 读取与加速度投影
 */
#include "imu_attitude.h"
#include "ins_task.h"
#include <math.h>

#define DEGTO_RAD 0.017453292519943295f
#define GRAVITY   9.81f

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
    float roll, pitch, cp, sp, sr, cr;
    float ax, ay, az;
    int i;

    if (out == 0)
        return -1;
    if (ins == 0)
        IMUAttitude_Init();
    if (ins == 0)
        return -1;

    roll = ins->Roll * DEGTO_RAD;
    pitch = ins->Pitch * DEGTO_RAD;
    out->roll = roll;
    out->pitch = pitch;
    out->yaw = ins->Yaw * DEGTO_RAD;

    for (i = 0; i < 3; i++)
    {
        out->gyro[i] = ins->Gyro[i];
        /* 杆臂当前为 0: 安装点即质心, 无需 a + α×d + ω×(ω×d) 修正 */
        out->accel_b[i] = ins->Accel[i];
    }

    cp = cosf(pitch);
    sp = sinf(pitch);
    sr = sinf(roll);
    cr = cosf(roll);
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
