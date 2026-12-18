/**
 * @file output_map.h
 * @brief 力矩 → DM4310 MIT 力矩指令 (同底盘 output_map)
 *
 * DM4310 用 DM MIT 模式 (位置+速度+力矩+Kp+Kd), 力控即把 τ 写入 torque_ref,
 * 与底盘腿同一套力矩通路. 需核对转矩常数方向与限幅.
 */
#ifndef GIMBAL_OUTPUT_MAP_H
#define GIMBAL_OUTPUT_MAP_H

#include "gimbal_internal.h"

/**
 * @brief 初始化 yaw/pitch DM4310 电机 (MIT 模式力矩直通), 存指针到 ctx
 */
void GimbalOutputMap_Init(GimbalContext *ctx);

/**
 * @brief 把限幅后的力矩指令 τ 写到 yaw/pitch 电机的 torque_ref (MIT 模式)
 */
void GimbalOutputMap_Apply(const GimbalTorqueCmd_t *tau, GimbalContext *ctx);

#endif /* GIMBAL_OUTPUT_MAP_H */
