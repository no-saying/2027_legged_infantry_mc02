/**
 * @file lqr_gain.h
 * @brief 腿长调度的 LQR 增益查表 (K 由 PC 端离线求解)
 *
 * K/候选配平输入来自 MuJoCo 辨识，摩擦处理见生成源 JSON，表在 lqr_ident_table.c:
 *   lqr_ident_K[grid][4][10], lqr_ident_ud[grid][4],
 *   lqr_ident_trim_pitch/swing[grid] (平衡点姿态, 作为参考)。
 * 按左右腿长平均值做一维线性插值。
 */
#ifndef CHASSIS_LQR_GAIN_H
#define CHASSIS_LQR_GAIN_H

#include "chassis_def.h"
#include <lqr_ident_table.h>

#ifndef LQR_IDENT_USE_LOADED_TRIM
#define LQR_IDENT_USE_LOADED_TRIM 0
#endif

void LQRGain_Init(void);

/**
 * @brief 按左右腿长取 K (4x10), 输出顺序:
 *        K[0] 轮左, K[1] 轮右, K[2] 腿左摆矩, K[3] 腿右摆矩
 */
void LQRGain_Get(float leg_len_left, float leg_len_right, float K[4][10]);

/**
 * @brief 按左右腿长取平衡前馈 u_d (4), 输出顺序同 K 的四个输入。
 *        来自 lqr_ident_ud[grid][4]，由表的 USE_TRIM_FEEDFORWARD 宏控制叠加。
 */
void LQRUd_Get(float leg_len_left, float leg_len_right, float ud[4]);

/**
 * @brief 按腿长取配平俯仰和平均摆角参考 (rad)。
 *        左右独立摆角使用 LQRTrimLegs_Get，任务入口由 USE_LOADED_TRIM 选择。
 */
void LQRTrim_Get(float leg_len_left, float leg_len_right,
                 float *pitch_ref, float *swing_ref);

/** 按腿长插值左右摆角参考，旧表使用共同摆角参考。 */
void LQRTrimLegs_Get(float leg_len_left, float leg_len_right, float swing_ref[2]);
/** 每条腿按自身腿长插值承重配平轴向力；无该数据的旧表返回 0。 */
void LQRSupport_Get(float leg_len_left, float leg_len_right, float force[2]);

#if defined(LQR_IDENT_HAS_LESO) && LQR_IDENT_HAS_LESO
/** 按左右腿长插值 LESO 的离散 A/B 与观测器增益 Lx/Ld。
 *  状态/输入基底与 BalanceControl_Update 内部 x/u 完全相同。 */
void LQRGain_GetLeso(float leg_len_left, float leg_len_right,
                     float A[10][10], float B[10][4],
                     float Lx[10][10], float Ld[4][10]);
#endif

#endif /* CHASSIS_LQR_GAIN_H */
