/**
 * @file anti_flip.h
 * @brief 防翻保护 (文档 13.13): 侧翻临界 (vω) 上限、偏航角加速度预算、
 *        大摆角降额、实测 LTR 监督、超限缩放。
 *
 * 作用于速度/航向角速度参考: 超限时按 v_scale/w_scale 缩放, 不改 LQR。
 */
#ifndef CHASSIS_ANTI_FLIP_H
#define CHASSIS_ANTI_FLIP_H

#include "chassis_def.h"
#include <stdint.h>

typedef struct
{
    uint8_t initialized;
    float last_vw_lim;
    float last_ltr_weight;
} AntiFlip_t;

typedef struct
{
    float speed;          /* 实测车速 m/s */
    float yaw_rate_cmd;   /* 偏航角速度指令 rad/s */
    float yaw_accel_cmd;  /* 偏航角加速度指令 rad/s^2 (已限幅) */
    float h;              /* 平均竖直腿高 m (l*cosθ) */
    float swing_abs_avg;  /* 两腿 |摆角| 平均 rad */
    float support[2];     /* 左右支撑力 N */
    uint8_t support_valid;
    uint8_t on_ground[2];
    uint8_t gyro_mode;    /* 小陀螺模式: 只缩平移不缩转速 */
} AntiFlipInput;

void AntiFlip_Init(AntiFlip_t *af);

/* 按防翻约束就地缩放速度/角速度参考 */
void AntiFlip_Apply(AntiFlip_t *af, const AntiFlipInput *in,
                    float *speed_ref, float *yaw_rate_ref);

#endif /* CHASSIS_ANTI_FLIP_H */
