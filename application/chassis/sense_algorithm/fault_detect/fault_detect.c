/**
 * @file fault_detect.c
 * @brief 异常分级与滞环计数
 */
#include "fault_detect.h"
#include <math.h>
#include <stddef.h>

#define DEG2RAD 0.017453292519943295f
#define C_MAX   100000.0f

static float clamp_counter(float value)
{
    if (value < 0.0f)
        return 0.0f;
    if (value > C_MAX)
        return C_MAX;
    return value;
}

void FaultDetect_Init(FaultDetect_t *fd)
{
    if (fd == 0)
        return;
    FaultDetect_Reset(fd);
    fd->initialized = 1U;
}

void FaultDetect_Reset(FaultDetect_t *fd)
{
    if (fd == 0)
        return;
    fd->c1 = fd->c2 = fd->c_ot = 0.0f;
}

void FaultDetect_Update(FaultDetect_t *fd, const ChassisState_t *state,
                        const JointState_t *joints, const IMUState_t *imu,
                        const ChassisVirtualInput_t *u,
                        uint8_t mode, float dt, ChassisDetect_t *detect)
{
    int a1 = 0, a2 = 0, dead = 0, over_turn = 0;
    uint8_t flight;
    int i;

    if (fd == 0 || state == 0 || joints == 0 || imu == 0 || detect == 0)
        return;
    if (!fd->initialized)
        FaultDetect_Init(fd);
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.005f;

    /* Invalid sensors are a hard fault in every mode, including Recovery.
     * Posture limits are mode-specific; they must not prevent a fallen robot
     * from ever leaving DEAD. Electrical health/estop are checked by FsmCore. */
    dead = !isfinite(state->s) || !isfinite(state->s_dot) ||
           !isfinite(state->phi) || !isfinite(state->phi_dot) ||
           !isfinite(state->theta_b) || !isfinite(state->theta_b_dot) ||
           !isfinite(imu->roll);
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        if (!isfinite(state->theta_l[i]) || !isfinite(state->theta_l_dot[i]) ||
            !isfinite(joints->leg[i].length) || !isfinite(joints->leg[i].swing) ||
            !isfinite(joints->leg[i].length_dot) || !isfinite(joints->leg[i].swing_dot))
            dead = 1;
    for (i = 0; i < 3; ++i)
        if (!isfinite(imu->gyro[i]) || !isfinite(imu->accel_b[i])) dead = 1;
    if (dead)
    {
        detect->fault = FAULT_DEAD;
        return;
    }

    /* Recovery has its own geometry/rate/deadline checks. DEAD and
     * RESURRECTION must allow a finite fallen pose to reach that controller. */
    if (mode == CHASSIS_MODE_RECOVERY)
    {
        FaultDetect_Reset(fd);
        detect->fault = FAULT_ALL_STABLE;
        return;
    }
    /* 过坎主动收腿期间允许大摆角和短暂失支撑, 由过坎逻辑处理. */
    if ((mode == CHASSIS_MODE_MATURE || mode == CHASSIS_MODE_FLIGHT) &&
        (detect->cross_bank[0] || detect->cross_bank[1] ||
         detect->cross_bank_grace))
    {
        FaultDetect_Reset(fd);
        detect->fault = FAULT_ALL_STABLE;
        return;
    }
#if CHASSIS_RECOVERY_FALL_SEQ
    if (mode == CHASSIS_MODE_DEAD || mode == CHASSIS_MODE_RESURRECTION)
    {
        FaultDetect_Reset(fd);
        detect->fault = FAULT_ALL_STABLE;
        return;
    }
#endif

    /* 飞行/跳跃/上台阶使用一套更宽的阈值: 空中无支撑或动作本身需要
     * 大摆角/收腿/腾空, 不能按站立工况 45° 摆角立即判死。 */
    flight = (mode == CHASSIS_MODE_FLIGHT || mode == CHASSIS_MODE_JUMP ||
              mode == CHASSIS_MODE_STEP) ? 1U : 0U;

    /* 立即致命项必须在 FAULT_FALLEN 之前判断: 摆角过大、劈叉过大、
     * 俯仰角速度过大要直接进 DEAD 断输出。之前先返回 FAULT_FALLEN 会
     * 自动进入 RECOVERY, 劈叉倒地后仍然继续驱动轮腿出力。
     * 2026-12-24: 正常行驶中 45° 瞬时摆角/劈叉门限会误触发失能，
     * 放宽到 Mature 75°(单腿)/75°(左右差)、Flight/Jump/STEP 90°。 */
    {
        float swing_dead = 75.0f;
        if (mode == CHASSIS_MODE_STEP || mode == CHASSIS_MODE_FLIGHT ||
            mode == CHASSIS_MODE_JUMP)
            swing_dead = 90.0f;
        if (!isfinite(state->s) || !isfinite(state->s_dot) ||
            !isfinite(state->phi) || !isfinite(state->theta_b) ||
            fabsf(state->theta_l[0]) > swing_dead * DEG2RAD ||
            fabsf(state->theta_l[1]) > swing_dead * DEG2RAD ||
            fabsf(state->theta_b_dot) > 4.0f * 3.14159265f)
            dead = 1;
    }
    /* 平衡阶段左右腿摆角差 >75° 视为劈叉, 立即 DEAD,
     * 不等到 a1 计数。 */
    if (mode == CHASSIS_MODE_MATURE &&
        fabsf(state->theta_l[0] - state->theta_l[1]) > 75.0f * DEG2RAD)
        dead = 1;

    /* 有限倒地: 只报告 FAULT_FALLEN; 状态机侧统一进 DEAD 零输出,
     * 不再自动进入 Recovery (Recovery 由操作手 SD 手动触发)。 */
    if (!dead && mode == CHASSIS_MODE_MATURE &&
        fabsf(state->theta_b_dot) < 6.0f && fabsf(imu->gyro[0]) < 6.0f &&
        fabsf(state->s_dot) < 2.0f &&
        (fabsf(state->theta_b) > 0.75f || fabsf(imu->roll) > 0.75f ||
         fabsf(state->theta_l[0]) > 1.15f ||
         fabsf(state->theta_l[1]) > 1.15f))
    {
        detect->fault = FAULT_FALLEN;
        return;
    }
    if (dead)
    {
        detect->fault = FAULT_DEAD;
        return;
    }

    if (!flight)
    {
        /* 一般异常 A1 (放宽避免正常加减速/过小坎误触发) */
        if (imu->accel_b[2] < 0.05f * 9.81f) a1 = 1;
        if (fabsf(imu->roll) > 55.0f * DEG2RAD) a1 = 1;
        if (fabsf(state->theta_b) > 55.0f * DEG2RAD) a1 = 1;
        if (fabsf(state->theta_b_dot) > 5.0f) a1 = 1;
        if (fabsf(state->s_dot) > 6.0f) a1 = 1;
        if (fabsf(state->theta_l[0] - state->theta_l[1]) > 75.0f * DEG2RAD) a1 = 1;

        /* 严重异常 A2: 更严格的阈值 */
        if (fabsf(state->theta_b) > 70.0f * DEG2RAD) a2 = 1;
        if (fabsf(state->theta_b_dot) > 7.5f) a2 = 1;
        if (fabsf(state->s_dot) > 8.0f) a2 = 1;
    }
    else
    {
        /* 飞行模式: 放宽阈值, 且不做失重判据 (空中本来就没有支撑力) */
        if (fabsf(state->theta_b) > 60.0f * DEG2RAD) a1 = 1;
        if (fabsf(state->theta_b_dot) > 6.0f) a1 = 1;
        if (fabsf(state->s_dot) > 8.0f) a1 = 1;
        if (fabsf(state->theta_l[0] - state->theta_l[1]) > 90.0f * DEG2RAD) a1 = 1;

        if (fabsf(state->theta_b) > 75.0f * DEG2RAD) a2 = 1;
        if (fabsf(state->theta_b_dot) > 8.0f) a2 = 1;
        if (fabsf(state->s_dot) > 10.0f) a2 = 1;
    }

    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        const LegState_t *leg = &joints->leg[i];
        float swing = fabsf(leg->swing);
        float swing_rate = fabsf(leg->swing_dot);
        float swing_a1 = flight ? 75.0f : 60.0f;
        float rate_a1 = flight ? 900.0f : 720.0f;
        float swing_a2 = flight ? 85.0f : 72.0f;
        float rate_a2 = flight ? 1080.0f : 900.0f;

        if (swing > swing_a1 * DEG2RAD) a1 = 1;
        if (swing_rate > rate_a1 * DEG2RAD) a1 = 1;
        if (fabsf(leg->tau_front) > 60.0f || fabsf(leg->tau_rear) > 60.0f) a1 = 1;
        if (!flight && leg->length > 0.32f && swing > 40.0f * DEG2RAD) a1 = 1;

        if (swing > swing_a2 * DEG2RAD) a2 = 1;
        if (swing_rate > rate_a2 * DEG2RAD) a2 = 1;
    }

    /* LQR 输出饱和 (PDF 11.2): 轮 >6 N·m 或 摆矩 >50 N·m 视为异常 */
    if (!flight && u != NULL)
    {
        for (i = 0; i < CHASSIS_WHEEL_NUM; i++)
            if (fabsf(u->wheel_torque[i]) >= 3.5f) a1 = 1;  /* 轮矩限幅 ±3, 饱和判据放到 3.5 */
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
            if (fabsf(u->leg_torque[i]) >= 49.0f) a1 = 1;
    }

    /* 翻倒判据只在落地模式有意义 */
    if (!flight && imu->accel_b[2] < 0.3f * 9.81f) over_turn = 1;

    fd->c1 = clamp_counter(fd->c1 + (a1 ? 1.0f : -1.0f));
    fd->c2 = clamp_counter(fd->c2 + (a2 ? 1.0f : -1.0f));
    fd->c_ot = clamp_counter(fd->c_ot + (over_turn ? 1.0f : -1.0f));

    if (dead)
        detect->fault = FAULT_DEAD;
    else if (fd->c1 * dt > 0.40f || fd->c2 * dt > 0.08f)
        detect->fault = FAULT_DANGEROUS;
    else if (fd->c1 * dt > 0.25f || fd->c2 * dt > 0.05f)
        detect->fault = FAULT_WARN;
    else if (fd->c_ot * dt > 0.60f)
        detect->fault = FAULT_OVER_TURN;
    else
        detect->fault = FAULT_ALL_STABLE;
}
