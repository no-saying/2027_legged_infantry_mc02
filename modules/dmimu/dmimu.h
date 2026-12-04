/**
 * @file dmimu.h
 * @brief 达妙 DM-IMU-L1 六轴惯性测量单元驱动 (经典 CAN)
 *
 * 协议参考: DM-IMU-L1 用户说明书 V1.4 (2026-11-19, 固件 2.1.0.0)。
 * 本驱动从 ZZU_LEG_CODE 的 RT-Thread 版本移植, 适配本工程 bsp_can / FreeRTOS / daemon。
 *
 * 请求帧 (主机 -> IMU), 发往从机 ID (默认 0x52):
 *   CC CMD OP DD DATA[4]
 * 数据/ACK 帧 (IMU -> 主机), 走 MST ID (默认 0x50):
 *   data DATA[0] = 0x01 加速度+温度, 0x02 陀螺, 0x03 欧拉, 0x04 四元数
 *   ack  CC CMD DD ACK RESULT[4]
 *
 * 数据保存为 DM-IMU 自身坐标系与单位, 不做轴向/符号变换:
 *   accel  m/s^2   x/y/z
 *   gyro   rad/s   x/y/z
 *   euler  degree  roll/pitch/yaw (官方驱动输出顺序)
 *   quat   w/x/y/z, 归一化
 *   temp   摄氏度
 */
#ifndef DMIMU_H
#define DMIMU_H

#include <stdint.h>
#include "bsp_can.h"

/* 本机 CAN ID (请求) 与 MST ID (数据/ACK), 在达妙上位机中配置 */
#define DMIMU_SLAVE_ID        0x52U
#define DMIMU_MASTER_ID       0x50U

/* DaemonTask 10ms 一次, 50 次 ≈ 500ms 无数据判定掉线 */
#define DMIMU_ONLINE_RELOAD   50U

/* 命令号, 用于 DMIMU_SendCmd() */
#define DMIMU_CMD_RESTART        0x00U
#define DMIMU_CMD_READ_ACCEL     0x01U
#define DMIMU_CMD_READ_GYRO      0x02U
#define DMIMU_CMD_READ_EULER     0x03U
#define DMIMU_CMD_READ_QUAT      0x04U
#define DMIMU_CMD_YAW_ZERO       0x05U
#define DMIMU_CMD_COM_TYPE       0x09U
#define DMIMU_CMD_SETTINGS_MODE  0x20U  /* 1=进入设置模式, 0=返回正常模式; 配置写必须在设置模式 */
#define DMIMU_CMD_INTERVAL       0x0AU  /* 主动上报周期 1..1000 ms */
#define DMIMU_CMD_ACTIVE_SWITCH  0x0BU  /* 0 关, 1 开 */
#define DMIMU_CMD_BAUD_INDEX     0x0CU
#define DMIMU_CMD_SLAVE_ID       0x0DU
#define DMIMU_CMD_MASTER_ID      0x0EU
#define DMIMU_CMD_OUTPUT_TYPES   0x0FU  /* 位图 */
#define DMIMU_CMD_SAVE           0xFEU
#define DMIMU_CMD_FACTORY_RESET  0xFFU

/* 主动输出类型位图 (CMD 0x0F) */
#define DMIMU_OUT_QUAT   (1U << 0)
#define DMIMU_OUT_EULER  (1U << 1)
#define DMIMU_OUT_GYRO   (1U << 2)
#define DMIMU_OUT_ACCEL  (1U << 3)  /* 加速度 + 温度 */

/* 一帧数据的时间戳与计数 */
typedef struct
{
    float accel[3];   // m/s^2
    float gyro[3];    // rad/s
    float euler[3];   // degree, roll/pitch/yaw
    float quat[4];    // w/x/y/z
    float temp_c;     // 摄氏度

    uint8_t temp_raw;
    uint32_t accel_count;
    uint32_t gyro_count;
    uint32_t euler_count;
    uint32_t quat_count;
    uint32_t last_ms;
    uint32_t accel_ms;
    uint32_t gyro_ms;
    uint32_t euler_ms;
    uint32_t quat_ms;
    uint64_t accel_us;
    uint64_t gyro_us;
    uint64_t euler_us;
    uint64_t quat_us;

    /* 最近一次配置 ACK */
    uint32_t ack_count;
    uint32_t ack_ms;
    uint8_t ack_cmd;
    uint8_t ack_code;   // 0 成功, 1 未知命令, 2 数据非法, 3 失败
    uint32_t ack_value;

    uint32_t error_count; // 非法帧计数
    uint8_t online;       // 收到有效数据帧后置 1, daemon 超时清 0
    uint32_t lost_count;  // online -> offline 次数
} DMIMU_Sample_s;

/* 调试监视用全局符号: Ozone/J-Link 直接 watch dmimu_sample / dmimu_can_instance */
extern DMIMU_Sample_s dmimu_sample;
extern CANInstance *dmimu_can_instance;
extern uint8_t dmimu_ack_map[0x21]; /* 各命令最近一次 ACK 码, 0=成功 1=命令不存在 2=数据非法 3=失败 */

/**
 * @brief 初始化 DM-IMU, 固定挂在 CAN3, 使用 DMIMU_SLAVE_ID / DMIMU_MASTER_ID,
 *        并配置为 2ms 主动上报 加速度/陀螺/欧拉。
 * @return 0 成功, 负数失败
 */
int DMIMU_Init(void);

/**
 * @brief 拷贝一份最新的解算数据 (临界区保护, 可在任务上下文调用)
 * @return 0 成功, -1 参数错误
 */
int DMIMU_Read(DMIMU_Sample_s *out);

/** @brief 是否在线 (收到过有效帧且未超时) */
uint8_t DMIMU_IsOnline(void);

/** @brief 周期挂载点; 主动上报模式下为空操作 (需在主循环以 >=100Hz 调用) */
void DMIMU_Task(void);

/* 配置接口 */
void DMIMU_SendCmd(uint8_t cmd, uint8_t op, uint32_t data);
void DMIMU_WriteReg(uint8_t cmd, uint32_t data);
void DMIMU_ReadReg(uint8_t cmd);
void DMIMU_SetActivePeriod(uint16_t period_ms);
void DMIMU_SetActiveSwitch(uint8_t on);
void DMIMU_SetOutputTypes(uint8_t bitmap);
void DMIMU_SetSlaveId(uint8_t id);
void DMIMU_SetMasterId(uint8_t id);
void DMIMU_SaveParams(void);
void DMIMU_Configure(uint16_t period_ms, uint8_t bitmap);

#endif // !DMIMU_H
