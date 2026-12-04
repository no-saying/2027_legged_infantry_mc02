/**
 ******************************************************************************
 * @file    dmimu.c
 * @brief   达妙 DM-IMU-L1 驱动, 从 ZZU_LEG_CODE (RT-Thread) 移植到本工程
 * @note    挂 CAN3 (与轮毂/超电共总线), 1 Mbps; 请求 ID 0x52, 数据/ACK ID 0x50
 ******************************************************************************
 */
#include "dmimu.h"
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "daemon.h"
#include <string.h>

#define DM_ACCEL_HALF   235.2f   /* 24 g 量程 */
#define DM_GYRO_HALF    34.88f   /* 2000 dps */
#define DM_PITCH_HALF   90.0f
#define DM_ROLL_HALF    180.0f
#define DM_QUAT_MAX     16383.0f

/* 数据帧长度与帧头 */
#define DMIMU_FRAME_LEN 8U

DMIMU_Sample_s dmimu_sample;
CANInstance *dmimu_can_instance;
/* 每条命令最近一次 ACK 结果, 调试/诊断用: dmimu_ack_map[0x0A] 等 */
uint8_t dmimu_ack_map[0x21];
static DaemonInstance *dm_daemon;
static uint8_t dm_registered;

static inline uint32_t DMIMU_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void DMIMU_ExitCritical(uint32_t primask)
{
    if (primask == 0U)
        __enable_irq();
}

static inline uint32_t DMIMU_Millis(void)
{
    return (uint32_t)DWT_GetTimeline_ms();
}

static float dm_u16_to_range(uint16_t v, float half)
{
    return ((float)v / 65535.0f) * (2.0f * half) - half;
}

static uint16_t dm_u16(const uint8_t *d, unsigned int i)
{
    return (uint16_t)((uint16_t)d[i] | ((uint16_t)d[i + 1] << 8));
}

/* CAN 接收回调, 在 FDCAN 中断上下文执行 */
static void DMIMUDecode(CANInstance *inst)
{
    const uint8_t *d = inst->rx_buff;
    uint32_t now_ms;
    uint64_t now_us;

    if (inst->rx_len != DMIMU_FRAME_LEN)
    {
        dmimu_sample.error_count++;
        return;
    }
    if (d[0] == 0xCCU) /* 配置 ACK: CC CMD DD ACK RESULT[4] */
    {
        if (d[2] == 0xDDU)
        {
            dmimu_sample.ack_cmd = d[1];
            dmimu_sample.ack_code = d[3];
            if (d[1] <= 0x20U)
                dmimu_ack_map[d[1]] = d[3];
            dmimu_sample.ack_value = (uint32_t)d[4] | ((uint32_t)d[5] << 8) |
                               ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
            dmimu_sample.ack_ms = DMIMU_Millis();
            dmimu_sample.ack_count++;
        }
        else
        {
            dmimu_sample.error_count++;
        }
        return;
    }

    now_ms = DMIMU_Millis();
    now_us = DWT_GetTimeline_us();
    switch (d[0])
    {
    case 0x01: /* 加速度 + 温度 */
        dmimu_sample.temp_raw = d[1];
        dmimu_sample.temp_c = (float)d[1];
        dmimu_sample.accel[0] = dm_u16_to_range(dm_u16(d, 2), DM_ACCEL_HALF);
        dmimu_sample.accel[1] = dm_u16_to_range(dm_u16(d, 4), DM_ACCEL_HALF);
        dmimu_sample.accel[2] = dm_u16_to_range(dm_u16(d, 6), DM_ACCEL_HALF);
        dmimu_sample.accel_count++;
        dmimu_sample.accel_ms = now_ms;
        dmimu_sample.accel_us = now_us;
        break;
    case 0x02: /* 陀螺 */
        dmimu_sample.gyro[0] = dm_u16_to_range(dm_u16(d, 2), DM_GYRO_HALF);
        dmimu_sample.gyro[1] = dm_u16_to_range(dm_u16(d, 4), DM_GYRO_HALF);
        dmimu_sample.gyro[2] = dm_u16_to_range(dm_u16(d, 6), DM_GYRO_HALF);
        dmimu_sample.gyro_count++;
        dmimu_sample.gyro_ms = now_ms;
        dmimu_sample.gyro_us = now_us;
        break;
    case 0x03: /* 欧拉角, 帧内顺序 pitch/yaw/roll -> 存 roll/pitch/yaw */
        dmimu_sample.euler[0] = dm_u16_to_range(dm_u16(d, 6), DM_ROLL_HALF);
        dmimu_sample.euler[1] = dm_u16_to_range(dm_u16(d, 2), DM_PITCH_HALF);
        dmimu_sample.euler[2] = dm_u16_to_range(dm_u16(d, 4), DM_ROLL_HALF);
        dmimu_sample.euler_count++;
        dmimu_sample.euler_ms = now_ms;
        dmimu_sample.euler_us = now_us;
        break;
    case 0x04: /* 四元数, 14-bit 高位在前 */
    {
        uint16_t w = (uint16_t)(((uint16_t)d[1] << 6) | (d[2] >> 2));
        uint16_t x = (uint16_t)(((uint16_t)(d[2] & 0x03U) << 12) |
                                ((uint16_t)d[3] << 4) | (d[4] >> 4));
        uint16_t y = (uint16_t)(((uint16_t)(d[4] & 0x0FU) << 10) |
                                ((uint16_t)d[5] << 2) | (d[6] >> 6));
        uint16_t z = (uint16_t)(((uint16_t)(d[6] & 0x3FU) << 8) | d[7]);
        dmimu_sample.quat[0] = 2.0f * (float)w / DM_QUAT_MAX - 1.0f;
        dmimu_sample.quat[1] = 2.0f * (float)x / DM_QUAT_MAX - 1.0f;
        dmimu_sample.quat[2] = 2.0f * (float)y / DM_QUAT_MAX - 1.0f;
        dmimu_sample.quat[3] = 2.0f * (float)z / DM_QUAT_MAX - 1.0f;
        dmimu_sample.quat_count++;
        dmimu_sample.quat_ms = now_ms;
        dmimu_sample.quat_us = now_us;
        break;
    }
    default:
        dmimu_sample.error_count++;
        return;
    }
    dmimu_sample.online = 1;
    dmimu_sample.last_ms = now_ms;
    if (dm_daemon)
        DaemonReload(dm_daemon);
}

static void DMIMULostCallback(void *owner)
{
    (void)owner;
    uint32_t primask = DMIMU_EnterCritical();
    if (dmimu_sample.online)
    {
        dmimu_sample.online = 0;
        dmimu_sample.lost_count++;
        LOGWARNING("[dmimu] DM-IMU offline");
    }
    DMIMU_ExitCritical(primask);
}

int DMIMU_Init(void)
{
    CAN_Init_Config_s cfg;
    Daemon_Init_Config_s dconf;

    if (dm_registered)
        return 0;

    memset(&dmimu_sample, 0, sizeof(dmimu_sample));

    memset(&cfg, 0, sizeof(cfg));
    cfg.can_handle = &hcan3;
    cfg.tx_id = DMIMU_SLAVE_ID;   /* 请求帧发往从机 ID */
    cfg.rx_id = DMIMU_MASTER_ID;  /* 数据/ACK 帧走 MST ID */
    cfg.can_module_callback = DMIMUDecode;
    cfg.id = NULL;
    dmimu_can_instance = CANRegister(&cfg);
    if (dmimu_can_instance == NULL)
    {
        LOGERROR("[dmimu] CAN register failed");
        return -1;
    }

    memset(&dconf, 0, sizeof(dconf));
    dconf.callback = DMIMULostCallback;
    dconf.owner_id = NULL;
    dconf.reload_count = DMIMU_ONLINE_RELOAD;
    dm_daemon = DaemonRegister(&dconf);
    if (dm_daemon == NULL)
    {
        LOGERROR("[dmimu] daemon register failed");
        return -2;
    }

    dm_registered = 1;
    LOGINFO("[dmimu] DM-IMU init on CAN3, slave=0x%02x mst=0x%02x",
            DMIMU_SLAVE_ID, DMIMU_MASTER_ID);
    return 0;
}

/**
 * @brief 主动上报模式: 只接收, 不发任何请求
 *
 * IMU 已在上位机中配置为 CAN 主动上报 (500 Hz, 温控开启), 驱动只需在
 * CAN 中断里接收解码。不要发请求帧, 避免和主动上报抢总线。
 */
void DMIMU_Task(void)
{
}

int DMIMU_Read(DMIMU_Sample_s *out)
{
    uint32_t primask;
    if (out == NULL)
        return -1;
    primask = DMIMU_EnterCritical();
    *out = dmimu_sample;
    DMIMU_ExitCritical(primask);
    return 0;
}

uint8_t DMIMU_IsOnline(void)
{
    uint32_t primask;
    uint8_t online;
    primask = DMIMU_EnterCritical();
    online = dmimu_sample.online;
    DMIMU_ExitCritical(primask);
    return online;
}

/* 请求帧: CC CMD OP DD DATA[4], 发往从机 ID */
void DMIMU_SendCmd(uint8_t cmd, uint8_t op, uint32_t data)
{
    if (dmimu_can_instance == NULL)
        return;
#ifdef FDCAN
    /* 只在整个 TX FIFO 满时跳过, 不阻塞控制任务;
     * 注意不能像单帧轮询那样要求 >2, 否则每 2ms 连发 3 帧时第 3 帧必被丢掉 */
    if (HAL_FDCAN_GetTxFifoFreeLevel(dmimu_can_instance->can_handle) == 0U)
        return;
#endif
    dmimu_can_instance->tx_buff[0] = 0xCCU;
    dmimu_can_instance->tx_buff[1] = cmd;
    dmimu_can_instance->tx_buff[2] = op ? 1U : 0U;
    dmimu_can_instance->tx_buff[3] = 0xDDU;
    dmimu_can_instance->tx_buff[4] = (uint8_t)(data);
    dmimu_can_instance->tx_buff[5] = (uint8_t)(data >> 8);
    dmimu_can_instance->tx_buff[6] = (uint8_t)(data >> 16);
    dmimu_can_instance->tx_buff[7] = (uint8_t)(data >> 24);
#ifdef FDCAN
    dmimu_can_instance->txconf.DataLength = FDCAN_DLC_BYTES_8;
#else
    dmimu_can_instance->txconf.DLC = 8;
#endif
    (void)CANTransmit(dmimu_can_instance, 1.0f);
}

void DMIMU_WriteReg(uint8_t cmd, uint32_t data)
{
    DMIMU_SendCmd(cmd, 1U, data);
}

void DMIMU_ReadReg(uint8_t cmd)
{
    DMIMU_SendCmd(cmd, 0U, 0U);
}

void DMIMU_SetActivePeriod(uint16_t period_ms)
{
    if (period_ms < 1U)
        period_ms = 1U;
    if (period_ms > 1000U)
        period_ms = 1000U;
    DMIMU_WriteReg(DMIMU_CMD_INTERVAL, period_ms);
}

void DMIMU_SetActiveSwitch(uint8_t on)
{
    DMIMU_WriteReg(DMIMU_CMD_ACTIVE_SWITCH, on ? 1U : 0U);
}

void DMIMU_SetOutputTypes(uint8_t bitmap)
{
    DMIMU_WriteReg(DMIMU_CMD_OUTPUT_TYPES, (uint32_t)(bitmap & 0x0FU));
}

void DMIMU_SetSlaveId(uint8_t id)
{
    DMIMU_WriteReg(DMIMU_CMD_SLAVE_ID, id);
}

void DMIMU_SetMasterId(uint8_t id)
{
    DMIMU_WriteReg(DMIMU_CMD_MASTER_ID, id);
}

void DMIMU_SaveParams(void)
{
    DMIMU_WriteReg(DMIMU_CMD_SAVE, 0);
}

/* 发送一条命令并等待该命令的 ACK (最多 timeout_ms), 返回 ACK 码, 0xFF=超时 */
static uint8_t DMIMU_CmdWaitAck(uint8_t cmd, uint8_t op, uint32_t data, uint32_t timeout_ms)
{
    uint32_t before = dmimu_sample.ack_count;
    uint32_t t0 = DMIMU_Millis();

    DMIMU_SendCmd(cmd, op, data);
    while ((DMIMU_Millis() - t0) < timeout_ms)
    {
        if (dmimu_sample.ack_count != before && dmimu_sample.ack_cmd == cmd)
            return dmimu_sample.ack_code;
    }
    return 0xFFU;
}

void DMIMU_Configure(uint16_t period_ms, uint8_t bitmap)
{
    /* 手册 V1.4: 除模式切换外, 配置写操作必须在设置模式下进行;
     * CAN 主动上报出厂关闭, 因此需要: 进设置模式 -> 周期/位图/开关 -> 退出。
     * 命令必须逐条发送, 上一条收到 ACK 后再发下一条。 */
    (void)DMIMU_CmdWaitAck(DMIMU_CMD_SETTINGS_MODE, 1U, 1U, 5U);
    (void)DMIMU_CmdWaitAck(DMIMU_CMD_INTERVAL, 1U, period_ms, 5U);
    (void)DMIMU_CmdWaitAck(DMIMU_CMD_OUTPUT_TYPES, 1U, bitmap, 5U);
    (void)DMIMU_CmdWaitAck(DMIMU_CMD_ACTIVE_SWITCH, 1U, 1U, 5U);
    (void)DMIMU_CmdWaitAck(DMIMU_CMD_SETTINGS_MODE, 1U, 0U, 5U);
}
