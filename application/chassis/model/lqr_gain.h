/**
 * @file lqr_gain.h
 * @brief 腿长调度的 LQR 增益查表 (K 由 PC 端离线求解)
 *
 * K/u_d/平衡姿态来自 mujoco 辨识 (带关节摩擦), 表在 lqr_ident_table.c:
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
 *        来自 mujoco 辨识表 model_ud[grid][4] (解析模型的 u_d 与实物
 *        平衡力矩相差约 4 倍, 会导致腿被持续向后推)。
 */
void LQRUd_Get(float leg_len_left, float leg_len_right, float ud[4]);

/**
 * @brief 按腿长取辨识出的平衡姿态 (俯仰/腿摆参考, rad)。
 *        K 是在这个姿态上线性化的, 参考必须用它, 否则控制点对不上。
 */
void LQRTrim_Get(float leg_len_left, float leg_len_right,
                 float *pitch_ref, float *swing_ref);

#endif /* CHASSIS_LQR_GAIN_H */
