/**
 * @file lqr_gain.c
 * @brief 云台 LQR 增益表
 *
 * 闭环 ë + k_vel*ė + k_pos*e = 0: k_pos=ωn², k_vel=2ζωn.
 * 2026-12-19 抗击打整定 (机械存在 ~11 Hz 传动/反馈谐振):
 *   ωn=20 rad/s (≈3.2 Hz), ζ=0.9 -> k_pos=400, k_vel=36.
 *   高 Kd 会激励 11 Hz 谐振, 因此保持 Kd 接近原值、主要提高刚度:
 *   等效 Kp≈J*k_pos: yaw≈11.5 N·m/rad (0.20 N·m/°), pitch≈10.7 N·m/rad;
 *   阻尼 Kd≈J*k_vel: yaw≈1.03 N·m·s/rad, pitch≈0.96 N·m·s/rad.
 */
#include "gimbal_lqr_gain.h"

static const GimbalLqrTable_t g_gimbal_lqr = {
    .yaw = {
        .k_pos = 400.0f,
        .k_vel = 36.0f,
    },
    .pitch = {
        .k_pos = 400.0f,
        .k_vel = 36.0f,
    },
};

const GimbalLqrTable_t *GimbalLqrGain_Get(void)
{
    return &g_gimbal_lqr;
}
