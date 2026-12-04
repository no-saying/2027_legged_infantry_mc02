/**
 * @file lqr_gain.h
 * @brief 腿长调度的 LQR 增益查表 (K 由 PC 端离线求解)
 *
 * 当前 K 表来自 model_generated.c 的解析模型输出:
 *   model_lqr_K[grid][4][10], 每个腿长点对应一组 U = -K X 的增益。
 * 该表不是实车/仿真辨识表，未完成验证前不要用于实车平衡。
 * 当前按左右腿长平均值做一维线性插值; 2-D 网格是后续 TODO。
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

#endif /* CHASSIS_LQR_GAIN_H */
