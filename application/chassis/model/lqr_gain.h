/**
 * @file lqr_gain.h
 * @brief 腿长调度的 LQR 增益查表 (K 由 PC 端离线求解)
 *
 * K/候选配平输入来自 mujoco 辨识 (带关节摩擦), 表在 lqr_ident_table.c:
 *   lqr_ident_K[grid][4][10], lqr_ident_ud[grid][4],
 *   lqr_ident_trim_pitch/swing[grid] (平衡点姿态, 作为参考)。
 * 按左右腿长平均值做一维线性插值。
 */
#ifndef CHASSIS_LQR_GAIN_H
#define CHASSIS_LQR_GAIN_H

#include "chassis_def.h"

void LQRGain_Init(void);

/**
 * @brief 按左右腿长取 K (4x10), 输出顺序:
 *        K[0] 轮左, K[1] 轮右, K[2] 腿左摆矩, K[3] 腿右摆矩
 */
void LQRGain_Get(float leg_len_left, float leg_len_right, float K[4][10]);

/**
 * @brief 按左右腿长取平衡前馈 u_d (4), 输出顺序同 K 的四个输入。
 *        来自 lqr_ident_ud[grid][4]；当前只观测，不叠加到控制输出。
 */
void LQRUd_Get(float leg_len_left, float leg_len_right, float ud[4]);

/**
 * @brief 按腿长取运行时姿态参考 (rad)。当前俯仰参考为 0，摆角表为 0；
 *        chassis.c 使用 theta_static 生成摆角参考，与闭环仿真相同。
 *        候选表的静态配平尚未通过，标记见 lqr_ident_table.h。
 */
void LQRTrim_Get(float leg_len_left, float leg_len_right,
                 float *pitch_ref, float *swing_ref);

#endif /* CHASSIS_LQR_GAIN_H */
