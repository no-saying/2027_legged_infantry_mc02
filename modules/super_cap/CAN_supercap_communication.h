/**
    ****************************(C) COPYRIGHT 2025 群星战队****************************
    * @file       CAN_supercap_communication.h
    * @brief      ICI SuperCap 800W 版 CAN 协议驱动
    * @note       协议来源: modules/super_cap/ICI_SuperCap_CAN_协议_800W版.pdf
    *             1 Mbps 经典 CAN, 标准 11 位 ID, DLC 8, 多字节小端
    *
    *  0x2C7  电容板 -> 主控 (10ms): 电池侧功率/能量/状态
    *         [0-1] max_discharge_power  u16  raw/100  W
    *         [2-3] base_power           u16  raw/100  W (负值按无符号回绕)
    *         [4-5] cap_energy_percent   i16  0-100 %
    *         [6-7] cap_state            u16  运行状态码
    *  0x2C8  主控 -> 电容板 (按需): 设置母线取电目标
    *         [0-1] power_target         u16  目标 W x 10
    *         [2-3] referee_power        u16  当前未参与控制, 填 0
    *         [4-5] rsvd1                u16  0x2012 (字节 12 20)
    *         [6-7] rsvd2                u16  0x0712 (字节 12 07)
    *  0x2C9  电容板 -> 主控 (10ms): 母线电压与电机侧总功率
    *         [0-3] bus_voltage_mv       u32  raw/1000 V
    *         [4-7] motor_power_cw       i32  raw/100  W (有符号)
    *
    @verbatim
    ==============================================================================

    ==============================================================================
    @endverbatim
    ****************************(C) COPYRIGHT 2025 群星战队****************************
*/

#ifndef CAN_SUPERCAP_COMMUNICATION_H
#define CAN_SUPERCAP_COMMUNICATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "bsp_can.h"
#include "stdint.h"

/* 800W 版协议 ID */
#define SUPERCAP_RX_ID_STATUS   0x2C7  // 电容板 -> 主控: 状态
#define SUPERCAP_TX_ID_POWER    0x2C8  // 主控 -> 电容板: 功率目标
#define SUPERCAP_RX_ID_POWER    0x2C9  // 电容板 -> 主控: 母线电压/电机功率

/* 母线取电目标范围, 超出按边界处理 */
#define SUPERCAP_POWER_MIN_W    15
#define SUPERCAP_POWER_MAX_W    800

/* 0x2C8 固定保留字 */
#define SUPERCAP_RSVD1          0x2012U
#define SUPERCAP_RSVD2          0x0712U

/* 运行状态码 (0x2C7 bytes 6-7) */
typedef enum
{
    SUPERCAP_STATE_STOP = 0,            // 停机
    SUPERCAP_STATE_SELF_BOOT = 1,       // 自举预充
    SUPERCAP_STATE_CLOSED_LOOP = 2,     // 闭环运行
    SUPERCAP_STATE_BUS_OVERVOLTAGE = 3, // 母线过压
    SUPERCAP_STATE_BUS_UNDERVOLTAGE = 4,// 母线欠压
    SUPERCAP_STATE_CAP_OVERVOLTAGE = 5, // 电容组过压
    SUPERCAP_STATE_ADC_FAULT = 6,       // ADC 采样故障
} SuperCapStateEnum;

/* 超级电容是否可用 */
typedef enum
{
    UNREADY = 0,
    READY = 1,
} SuperCapReadyEnum;

/* 发送给超级电容的数据 (0x2C8) */
typedef struct
{
    uint16_t power_target_w;  // 母线取电目标, 15..800 W (发帧时 x10)
    uint16_t referee_power_w; // 裁判系统功率, 当前未参与控制
} CAN_SuperCapTXDataTypeDef;

/* 从超级电容接收到的数据 */
typedef struct
{
    /* 0x2C7 */
    float MaxDischargePowerW;      // 最大允许放电功率, W (原始值/100)
    float BasePowerW;              // 电池侧母线实测功率, W (有符号)
    int16_t SuperCapEnergy;        // 可用能量 0-100 %
    SuperCapStateEnum SuperCapState;
    SuperCapReadyEnum SuperCapReady;

    /* 0x2C9 */
    float BusVoltageV;             // 母线电压, V
    float MotorPowerW;             // 电机侧总功率, W (有符号)

    uint32_t LastStatusTick;       // 最近一次 0x2C7 时间戳
    uint32_t LastPowerTick;        // 最近一次 0x2C9 时间戳
} CAN_SuperCapRXDataTypeDef;

typedef struct
{
    CANInstance *can_ins;       // 0x2C7 RX / 0x2C8 TX
    CANInstance *can_ins_power; // 0x2C9 RX
    CAN_SuperCapTXDataTypeDef TX_Temp;
    CAN_SuperCapRXDataTypeDef CAN_SuperCapRXData;
    uint32_t LastCapTick;       // 最近一次有效状态帧时间戳
    uint32_t NowCapTick;
    uint32_t DeltaCapTick;
    uint32_t EnergyUpdateTick;  // 上次累计底盘能量的时刻
    uint32_t chassis_energy_in_gamming; // 累计底盘能量, J
    float chassis_energy_fraction_j;    // 保留不足 1 J 的累计量
    uint32_t ErrorCount;
    volatile uint8_t StatusReceived;    // 至少收到过一帧有效 0x2C7
} SuperCap_s;

/* 读取接口 */
uint8_t get_supercap_online_state(void);
SuperCapStateEnum get_supercap_state(void);
float get_battery_voltage_from_supercap(void);
uint8_t get_supercap_energy(void);
uint32_t get_chassis_energy_from_supercap(void);

/* 0x2C9 电机侧总功率 / 0x2C7 电池侧功率 / 0x2C9 帧在线状态。 */
float get_supercap_motor_power(void);
float get_supercap_base_power(void);
uint8_t get_supercap_power_online_state(void);

/* 发送 0x2C8 功率目标 */
void SuperCapSend(SuperCap_s *instance);

/* 初始化, 传入 CAN 句柄 (本工程为 &hcan3) */
SuperCap_s *SuperCapInit(FDCAN_HandleTypeDef *can_handle);

#ifdef __cplusplus
}
#endif

#endif // CAN_SUPERCAP_COMMUNICATION_H
