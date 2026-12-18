/**
 * @file lqr_gain.h
 * @brief 云台 LQR 增益表 (离线由脚本按 lqr_ident_table 的 J/B 生成, 同底盘 lqr_gain)
 *
 * 误差态 e=[θ−θ_des, θ̇−θ̇_des], 反馈 τ_fb = J·(−k_pos·e − k_vel·ė).
 * 闭环: ë + k_vel·ė + k_pos·e = 0 → k_pos=ωn², k_vel=2ζωn.
 */
#ifndef GIMBAL_LQR_GAIN_H
#define GIMBAL_LQR_GAIN_H

typedef struct
{
    float k_pos;   /* 位置增益 */
    float k_vel;   /* 速度增益 */
} GimbalAxisLqr_t;

typedef struct
{
    GimbalAxisLqr_t yaw;
    GimbalAxisLqr_t pitch;
} GimbalLqrTable_t;

/* TODO: 由 tools/gimbal_model/ 脚本生成数值 */
const GimbalLqrTable_t *GimbalLqrGain_Get(void);

#endif /* GIMBAL_LQR_GAIN_H */
