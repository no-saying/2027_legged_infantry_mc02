/**
 * @file sensor_snapshot.c
 * @brief 原始传感器采集
 */
#include "sensor_snapshot.h"
#include "dmmotor.h"
#include "dji_motor.h"
#include "daemon.h"
#include "bsp_dwt.h"
#include "CAN_supercap_communication.h"
#include <math.h>
#include <string.h>

#define DEG2RAD 0.017453292519943295f
#define GRAVITY 9.81f

static SensorSnapshotConfig_t cfg;
static uint8_t initialized;


void SensorSnapshot_Init(const SensorSnapshotConfig_t *config)
{
    if (config != 0)
        cfg = *config;
    else
        memset(&cfg, 0, sizeof(cfg));
    initialized = 1U;
}

void SensorSnapshot_Update(SensorRaw_t *out)
{
    /* 采样时间戳用 HAL 时基；六电机在线状态统一由各自 Daemon 判定。 */
    uint32_t now_ms = HAL_GetTick();
    int i;

    if (out == 0)
        return;
    if (!initialized)
        SensorSnapshot_Init(0);

    memset(out, 0, sizeof(*out));
    out->timestamp_ms = now_ms;

    /* DM 腿部编码器/速度/力矩, ID1..ID4。
     * 反馈超时(典型场景: DEAD 失能后 DM 不再回帧)时保留最后一次有效角度,
     * 绝不能清零: 清零会经标定+运动学外推出 421mm/-74° 的假姿态, 触发
     * |θ|>35° 的 FAULT_DEAD, 而 FAULT_DEAD 又强制 DEAD/失能 -> 反馈永远
     * 不恢复, 系统锁死只能断电复位。leg_online 仍如实反映反馈是否新鲜,
     * 控制层用 leg_online 做门控, 不会拿旧角度去驱动关节。 */
    for (i = 0; i < 4; i++)
    {
        DMMotorInstance *motor = (DMMotorInstance *)cfg.leg_motors[i];
        if (motor != 0 && motor->feedback_count != 0U)
        {
            /* DM 协议位置在 ±12.5rad 附近回绕(≈±4π); 用 total_round
             * 补偿后的连续角, 否则恢复多圈翻转后关节角出现固定偏差。 */
            out->e_id[i] = DMMotorGetUnwrappedPosition(motor);
            out->e_rate_id[i] = motor->measure.velocity;
            out->tau_id[i] = motor->measure.torque;
            out->leg_online[i] =
                (motor->motor_daemon != 0 && DaemonIsOnline(motor->motor_daemon))
                    ? 1U : 0U;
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

    /* IMU: 只用 INS (BMI088 + QuaternionEKF) */
    if (IMUAttitude_Update(&out->imu) != 0)
        out->imu.valid = 0U;

    /* 超电 */
    out->bus_voltage = get_battery_voltage_from_supercap();
    out->supercap_energy_pct = (float)get_supercap_energy();
    out->supercap_ready = get_supercap_online_state();
}

uint8_t SensorSnapshot_PowerReady(const SensorRaw_t *snapshot)
{
    int i;
    if (snapshot == 0 || !snapshot->imu.valid)
        return 0U;
    for (i = 0; i < CHASSIS_LEG_NUM * 2; ++i)
        if (!snapshot->leg_online[i]) return 0U;
    for (i = 0; i < CHASSIS_WHEEL_NUM; ++i)
        if (!snapshot->wheel_online[i]) return 0U;
    return 1U;
}
