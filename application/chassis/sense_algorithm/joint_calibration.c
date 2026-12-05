/**
 * @file joint_calibration.c
 * @brief 零点/耦合标定实现, 常数来自 2026-12-02 实测标定
 */
#include "joint_calibration.h"

/* 实测姿态对应的主动关节角, 顺序 [thigh_L, rocker_L1, thigh_R, rocker_R1]
 * = [RF front, RF rear, LF front, LF rear] = [ID2, ID4, ID1, ID3]。
 * 由 MJCF 反解 l=0.330 m, theta=-90deg 得到。 */
static const float q_ref_active[4] = {
    3.83288538f,   /* thigh_L  (RF front, ID2) */
    2.28721236f,   /* rocker_L1 (RF rear, ID4) */
    -2.45030296f,  /* thigh_R  (LF front, ID1) */
    2.24642859f    /* rocker_R1 (LR rear, ID3) */
};

/* 电机顺序 [ID2, ID4, ID1, ID3] 下的参考编码器 */
static const float e_ref_motor[4] = {
    -0.972126f,  /* ID2 */
    0.352674f,   /* ID4 */
    0.304643f,   /* ID1 */
    -1.525330f   /* ID3 */
};

/* ZZU motor_to_active_position (active = A * motor) */
static const float A[4][4] = {
    { 0.0f, -1.0f, 0.0f, 0.0f},
    {-1.0f,  1.0f, 0.0f, 0.0f},
    { 0.0f,  0.0f, 0.0f, 1.0f},
    { 0.0f,  0.0f, 1.0f,-1.0f}
};

/* ZZU active_to_motor_position (motor = A^-1 * active) */
static const float A_inv[4][4] = {
    {-1.0f, -1.0f, 0.0f, 0.0f},
    {-1.0f,  0.0f, 0.0f, 0.0f},
    { 0.0f,  0.0f, 1.0f, 1.0f},
    { 0.0f,  0.0f, 1.0f, 0.0f}
};

void JointCalibration_Init(void)
{
    /* 常数标定, 无需初始化 */
}

void JointCalibration_MotorToActive(const float e_id[4], float q_active[4])
{
    float e_motor[4];
    int i, j;

    if (e_id == 0 || q_active == 0)
        return;

    /* ID 顺序 -> ZZU 电机顺序 [ID2, ID4, ID1, ID3] */
    e_motor[0] = e_id[1];
    e_motor[1] = e_id[3];
    e_motor[2] = e_id[0];
    e_motor[3] = e_id[2];

    for (i = 0; i < 4; i++)
    {
        float delta = 0.0f;
        for (j = 0; j < 4; j++)
            delta += A[i][j] * (e_motor[j] - e_ref_motor[j]);
        /* 多圈编码器在断电/上电后可能丢失整圈计数 (实测右腿丢过一圈,
         * 使 q_active 偏离 2π, poly2d 外推出 ±数千度 -> FAULT_DEAD)。
         * 把偏差归一到 [-π, π]: 工作范围内关节角相对标定零点不超过 ±π,
         * 因此取最近等价角是唯一正确的解。 */
        while (delta > 3.14159265f) delta -= 6.28318531f;
        while (delta < -3.14159265f) delta += 6.28318531f;
        q_active[i] = q_ref_active[i] + delta;
    }
}

void JointCalibration_ActiveToMotor(const float q_active[4], float e_id[4])
{
    float e_motor[4];
    int i, j;

    if (q_active == 0 || e_id == 0)
        return;

    for (i = 0; i < 4; i++)
    {
        float delta = 0.0f;
        for (j = 0; j < 4; j++)
            delta += A_inv[i][j] * (q_active[j] - q_ref_active[j]);
        e_motor[i] = e_ref_motor[i] + delta;
    }

    /* ZZU 电机顺序 -> ID 顺序 */
    e_id[0] = e_motor[2];
    e_id[1] = e_motor[0];
    e_id[2] = e_motor[3];
    e_id[3] = e_motor[1];
}

void JointCalibration_MotorToActiveRate(const float e_rate_id[4], float q_rate_active[4])
{
    float e_rate_motor[4];
    int i, j;

    if (e_rate_id == 0 || q_rate_active == 0)
        return;

    e_rate_motor[0] = e_rate_id[1];
    e_rate_motor[1] = e_rate_id[3];
    e_rate_motor[2] = e_rate_id[0];
    e_rate_motor[3] = e_rate_id[2];

    for (i = 0; i < 4; i++)
    {
        float sum = 0.0f;
        for (j = 0; j < 4; j++)
            sum += A[i][j] * e_rate_motor[j];
        q_rate_active[i] = sum;
    }
}

void JointCalibration_MotorToActiveForce(const float tau_motor_id[4], float tau_active[4])
{
    float tau_motor[4];
    int i, j;

    if (tau_motor_id == 0 || tau_active == 0)
        return;

    tau_motor[0] = tau_motor_id[1];
    tau_motor[1] = tau_motor_id[3];
    tau_motor[2] = tau_motor_id[0];
    tau_motor[3] = tau_motor_id[2];

    /* tau_active = A^-T * tau_motor, A^-T = (A_inv)^T */
    for (i = 0; i < 4; i++)
    {
        float sum = 0.0f;
        for (j = 0; j < 4; j++)
            sum += A_inv[j][i] * tau_motor[j];
        tau_active[i] = sum;
    }
}

void JointCalibration_ActiveToMotorForce(const float tau_active[4], float tau_motor_id[4])
{
    float tau_motor[4];
    int i, j;

    if (tau_active == 0 || tau_motor_id == 0)
        return;

    /* tau_motor = A^T * tau_active */
    for (i = 0; i < 4; i++)
    {
        float sum = 0.0f;
        for (j = 0; j < 4; j++)
            sum += A[j][i] * tau_active[j];
        tau_motor[i] = sum;
    }

    /* ZZU 电机顺序 -> ID 顺序 */
    tau_motor_id[0] = tau_motor[2];
    tau_motor_id[1] = tau_motor[0];
    tau_motor_id[2] = tau_motor[3];
    tau_motor_id[3] = tau_motor[1];
}

void JointCalibration_GetLegJoints(const float e_id[4], LegSide_e side,
                                   float *front, float *rear)
{
    float q[4];

    JointCalibration_MotorToActive(e_id, q);
    if (side == LEG_SIDE_RIGHT)
    {
        /* 物理右 = MJCF L: active[0]=thigh_L, active[1]=rocker_L1 */
        if (front) *front = q[0];
        if (rear) *rear = q[1];
    }
    else
    {
        /* 物理左 = MJCF R: active[2]=thigh_R, active[3]=rocker_R1 */
        if (front) *front = q[2];
        if (rear) *rear = q[3];
    }
}

void JointCalibration_GetActiveRef(float q_ref[4])
{
    int i;

    if (q_ref == 0)
        return;
    for (i = 0; i < 4; i++)
        q_ref[i] = q_ref_active[i];
}
