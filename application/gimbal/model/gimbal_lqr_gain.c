/**
 * @file lqr_gain.c
 * @brief 云台 LQR 增益表
 */
#include "gimbal_lqr_gain.h"

static const GimbalLqrTable_t g_gimbal_lqr = {
    .yaw = {
        .k_pos = 475.0f,
        .k_vel = 40.0f,
    },
    .pitch = {
        .k_pos = 500.0f,
        .k_vel = 44.0f,
    },
};

const GimbalLqrTable_t *GimbalLqrGain_Get(void)
{
    return &g_gimbal_lqr;
}
