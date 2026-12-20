/**
 * @file lqr_ident_table.c
 * @brief 云台系统辨识参数表 J/B/Fc (2026-12-19 重装后 USB 直接力矩辨识结果)
 *
 * 方法: 150~200 ms 视觉/编码器角速度积分模型
 *   tau_body = J*omega_dot + B*omega + Fc*sign(omega) - G_phys
 * yaw  tau_body=+tau_motor; pitch tau_body=-tau_motor (正电机力矩抬头).
 * 数据: 阶跃/方波/正弦 (yaw ±0.8 N·m, pitch ±0.5 N·m), 100 Hz GID 遥测.
 * 统计 1σ: yaw J±0.0005 B±0.01 Fc±0.013; pitch J±0.0005 B±0.015 Fc±0.010.
 */
#include "gimbal_lqr_ident_table.h"

static const GimbalIdentTable_t g_gimbal_ident = {
    .yaw = {
        .J  = 0.0290f,
        .B  = 0.064f,
        .Fc = 0.549f,
    },
    .pitch = {
        .J  = 0.0255f,
        .B  = 0.069f,
        .Fc = 0.108f,
    },
};

const GimbalIdentTable_t *GimbalIdent_Get(void)
{
    return &g_gimbal_ident;
}
