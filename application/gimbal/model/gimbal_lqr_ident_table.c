/**
 * @file lqr_ident_table.c
 * @brief 云台系统辨识参数表 J/B/Fc (2026-12-22 复测)
 */
#include "gimbal_lqr_ident_table.h"

static const GimbalIdentTable_t g_gimbal_ident = {
    .yaw = {
        .J  = 0.0302f,
        .B  = 0.109f,
        .Fc = 0.818f,
    },
    .pitch = {
        .J  = 0.0347f,
        .B  = 0.038f,
        .Fc = 0.083f,
    },
};

const GimbalIdentTable_t *GimbalIdent_Get(void)
{
    return &g_gimbal_ident;
}
