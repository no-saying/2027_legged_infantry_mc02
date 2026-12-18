/**
  ****************************(C) COPYRIGHT 2025 群星战队****************************
  * @file       CAN_supercap_communication.c
  * @brief      ICI SuperCap 800W 版 CAN 协议驱动
  * @note       0x2C7/0x2C9 接收, 0x2C8 发送; 挂 CAN3
  *
  * 历史:
  *   V1.0  2025-04-20  群星战队  旧版 (0x001/0x100)
  *   V2.0  2026-12-02           按 800W 版协议重写
  ****************************(C) COPYRIGHT 2025 群星战队****************************
*/

#include "CAN_supercap_communication.h"
#include "main.h"
#include "stdint.h"
#include <string.h>
#include <stdlib.h>

static SuperCap_s *SuperCap = NULL;

static inline uint16_t le_u16(const uint8_t *d)
{
    return (uint16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
}

static inline uint32_t le_u32(const uint8_t *d)
{
    return (uint32_t)d[0] | ((uint32_t)d[1] << 8) |
           ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
}

/**
  * @brief  0x2C7 状态帧: 最大放电功率 / 电池侧功率 / 能量百分比 / 状态码
  */
static void SuperCapStatusCallback(CANInstance *_instance)
{
    const uint8_t *d = _instance->rx_buff;
    SuperCap_s *sc = SuperCap;
    int16_t base_raw;

    if (sc == NULL)
        return;
    if (_instance->rx_len < 8U)
    {
        sc->ErrorCount++;
        return;
    }

    sc->CAN_SuperCapRXData.MaxDischargePowerW = (float)le_u16(&d[0]) / 100.0f;

    base_raw = (int16_t)le_u16(&d[2]); // 负功率在无符号字段中回绕
    sc->CAN_SuperCapRXData.BasePowerW = (float)base_raw / 100.0f;

    sc->CAN_SuperCapRXData.SuperCapEnergy = (int16_t)le_u16(&d[4]);

    sc->CAN_SuperCapRXData.SuperCapState = (SuperCapStateEnum)le_u16(&d[6]);
    sc->CAN_SuperCapRXData.SuperCapReady =
        (sc->CAN_SuperCapRXData.SuperCapState == SUPERCAP_STATE_CLOSED_LOOP) ? READY : UNREADY;

    sc->LastCapTick = HAL_GetTick();
    sc->CAN_SuperCapRXData.LastStatusTick = sc->LastCapTick;
    sc->StatusReceived = 1U;
}

/**
  * @brief  0x2C9 功率帧: 母线电压 (mV) / 电机侧总功率 (cW)
  */
static void SuperCapPowerCallback(CANInstance *_instance)
{
    const uint8_t *d = _instance->rx_buff;
    SuperCap_s *sc = SuperCap;
    int32_t power_cw;

    if (sc == NULL)
        return;
    if (_instance->rx_len < 8U)
    {
        sc->ErrorCount++;
        return;
    }

    sc->CAN_SuperCapRXData.BusVoltageV = (float)le_u32(&d[0]) / 1000.0f;
    power_cw = (int32_t)le_u32(&d[4]);
    sc->CAN_SuperCapRXData.MotorPowerW = (float)power_cw / 100.0f;
    sc->CAN_SuperCapRXData.LastPowerTick = HAL_GetTick();
}

/**
  * @brief  获取超级电容在线状态, 1 在线, 0 离线
  * @note   以 0x2C7 为准, 超过 1s 未收到即判离线; 同时累计底盘能量
  */
uint8_t get_supercap_online_state(void)
{
    uint32_t energy_elapsed;

    if (SuperCap == NULL)
        return 0;

    SuperCap->NowCapTick = HAL_GetTick();
    SuperCap->DeltaCapTick = SuperCap->NowCapTick - SuperCap->LastCapTick;
    energy_elapsed = SuperCap->NowCapTick - SuperCap->EnergyUpdateTick;
    SuperCap->EnergyUpdateTick = SuperCap->NowCapTick;

    if (SuperCap->StatusReceived && SuperCap->DeltaCapTick <= 1000U &&
        SuperCap->CAN_SuperCapRXData.SuperCapReady == READY)
    {
        float energy_j = SuperCap->CAN_SuperCapRXData.BasePowerW *
                         (float)energy_elapsed * 0.001f +
                         SuperCap->chassis_energy_fraction_j;
        if (energy_j > 0.0f)
        {
            uint32_t whole_j = (uint32_t)energy_j;
            SuperCap->chassis_energy_in_gamming += whole_j;
            SuperCap->chassis_energy_fraction_j = energy_j - (float)whole_j;
        }
        else
        {
            SuperCap->chassis_energy_fraction_j = 0.0f;
        }
    }

    return (SuperCap->StatusReceived && SuperCap->DeltaCapTick <= 1000U) ? 1U : 0U;
}

/**
  * @brief  获取根据超级电容功率累计的底盘能量, 单位 J
  */
uint32_t get_chassis_energy_from_supercap(void)
{
    return (SuperCap == NULL) ? 0U : SuperCap->chassis_energy_in_gamming;
}

float get_supercap_motor_power(void)
{
    return (SuperCap == NULL) ? 0.0f : SuperCap->CAN_SuperCapRXData.MotorPowerW;
}

float get_supercap_base_power(void)
{
    return (SuperCap == NULL) ? 0.0f : SuperCap->CAN_SuperCapRXData.BasePowerW;
}

uint8_t get_supercap_power_online_state(void)
{
    uint32_t now;
    if (SuperCap == NULL || SuperCap->CAN_SuperCapRXData.LastPowerTick == 0U)
        return 0U;
    now = HAL_GetTick();
    return ((uint32_t)(now - SuperCap->CAN_SuperCapRXData.LastPowerTick) <= 1000U)
               ? 1U : 0U;
}

/**
  * @brief  获取超级电容运行状态
  */
SuperCapStateEnum get_supercap_state(void)
{
    return (SuperCap == NULL) ? SUPERCAP_STATE_STOP
                              : SuperCap->CAN_SuperCapRXData.SuperCapState;
}

/**
  * @brief  获取母线电压, 单位 V (0x2C9)
  */
float get_battery_voltage_from_supercap(void)
{
    return (SuperCap == NULL) ? 0.0f : SuperCap->CAN_SuperCapRXData.BusVoltageV;
}

/**
  * @brief  获取超级电容可用能量, 0-100 %
  */
uint8_t get_supercap_energy(void)
{
    int16_t energy;
    if (SuperCap == NULL)
        return 0U;
    energy = SuperCap->CAN_SuperCapRXData.SuperCapEnergy;
    if (energy < 0)
        energy = 0;
    if (energy > 100)
        energy = 100;
    return (uint8_t)energy;
}

/**
  * @brief  发送 0x2C8 母线取电目标
  * @note   power_target 按 W x10 编码, 范围 15-800 W, 越界按边界处理;
  *         referee_power 当前未参与控制, 默认填 0。
  */
void SuperCapSend(SuperCap_s *instance)
{
    uint16_t target;
    uint16_t target_x10;
    uint16_t referee_x10;
    uint8_t *tx;

    if (instance == NULL || instance->can_ins == NULL)
        return;

    target = instance->TX_Temp.power_target_w;
    if (target < SUPERCAP_POWER_MIN_W)
        target = SUPERCAP_POWER_MIN_W;
    if (target > SUPERCAP_POWER_MAX_W)
        target = SUPERCAP_POWER_MAX_W;
    target_x10 = (uint16_t)(target * 10U);
    referee_x10 = (uint16_t)(instance->TX_Temp.referee_power_w * 10U);

    tx = instance->can_ins->tx_buff;
    tx[0] = (uint8_t)(target_x10 & 0xFFU);
    tx[1] = (uint8_t)(target_x10 >> 8);
    tx[2] = (uint8_t)(referee_x10 & 0xFFU);
    tx[3] = (uint8_t)(referee_x10 >> 8);
    tx[4] = (uint8_t)(SUPERCAP_RSVD1 & 0xFFU);        // 12
    tx[5] = (uint8_t)(SUPERCAP_RSVD1 >> 8);           // 20
    tx[6] = (uint8_t)(SUPERCAP_RSVD2 & 0xFFU);        // 12
    tx[7] = (uint8_t)(SUPERCAP_RSVD2 >> 8);           // 07

#ifdef FDCAN
    instance->can_ins->txconf.DataLength = FDCAN_DLC_BYTES_8;
#else
    instance->can_ins->txconf.DLC = 8;
#endif
    CANTransmit(instance->can_ins, 1);
}

SuperCap_s *SuperCapInit(FDCAN_HandleTypeDef *can_handle)
{
    CAN_Init_Config_s status_cfg;
    CAN_Init_Config_s power_cfg;

    SuperCap = (SuperCap_s *)malloc(sizeof(SuperCap_s));
    if (SuperCap == NULL)
        return NULL;
    memset(SuperCap, 0, sizeof(SuperCap_s));
    SuperCap->EnergyUpdateTick = HAL_GetTick();

    /* 0x2C7 状态帧; 发送走 0x2C8 */
    memset(&status_cfg, 0, sizeof(status_cfg));
    status_cfg.can_handle = can_handle;
    status_cfg.tx_id = SUPERCAP_TX_ID_POWER;
    status_cfg.rx_id = SUPERCAP_RX_ID_STATUS;
    status_cfg.can_module_callback = SuperCapStatusCallback;
    status_cfg.id = SuperCap;
    SuperCap->can_ins = CANRegister(&status_cfg);

    /* 0x2C9 母线电压/电机功率帧 */
    memset(&power_cfg, 0, sizeof(power_cfg));
    power_cfg.can_handle = can_handle;
    power_cfg.tx_id = SUPERCAP_TX_ID_POWER;
    power_cfg.rx_id = SUPERCAP_RX_ID_POWER;
    power_cfg.can_module_callback = SuperCapPowerCallback;
    power_cfg.id = SuperCap;
    SuperCap->can_ins_power = CANRegister(&power_cfg);

    if (SuperCap->can_ins == NULL || SuperCap->can_ins_power == NULL)
    {
        free(SuperCap);
        SuperCap = NULL;
        return NULL;
    }

    SuperCap->TX_Temp.power_target_w = 50; // 上电默认 50 W
    SuperCap->TX_Temp.referee_power_w = 0;
    return SuperCap;
}
