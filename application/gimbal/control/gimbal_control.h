/**
 * @file gimbal_control.h
 * @brief 云台 LQR + 计算力矩内环 (核心, 同底盘 balance_control)
 *
 * τ = J·θ̈_des + B·θ̇_des + G(θ,base) + Fc          ← 计算力矩前馈
 *   + J·(−k_pos·(θ−θ_des) − k_vel·(θ̇−θ̇_des))      ← LQR 反馈
 *
 * 两模式(自瞄轨迹/遥控角度)共用本内环, 差别只在 reference.c 生成的参考.
 */
#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H

#include "gimbal_internal.h"

void GimbalControl_Init(void);

/**
 * @brief 每拍计算力矩指令: ctx->state/ref/base → ctx->torque_cmd
 */
void GimbalControl_Update(GimbalContext *ctx);

#endif /* GIMBAL_CONTROL_H */
