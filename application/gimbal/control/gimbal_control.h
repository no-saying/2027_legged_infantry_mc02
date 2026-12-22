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
/* 清除积分器 (模式切换/调试/急停时调用, 防止旧积分产生突跳力矩) */
void GimbalControl_Reset(void);

/**
 * @brief 每拍计算力矩指令: ctx->state/ref/base → ctx->torque_cmd
 */
void GimbalControl_Update(GimbalContext *ctx);

/* USB 调试在线整定 (仅调试模式使用): 12 个参数依次为
 * yaw_fc_pos, yaw_fc_neg, pitch_fc_pos, pitch_fc_neg,
 * yaw_ki, pitch_ki, yaw_kp, yaw_kv, pitch_kp, pitch_kv,
 * yaw_int_mode, pitch_int_mode (0=速度门控, 1=目标静止才积分, 2=误差带内总积分) */
void GimbalControl_SetTune(const float *p, uint8_t n);

#endif /* GIMBAL_CONTROL_H */
