/**
 * @file liftoff_knn.h
 * @brief 离地检测 KNN (参考 /home/yeht/chassis/algorithm/KNN.c)
 *
 * 12 维特征 (顺序必须与 liftoff_knn_model.h/训练数据一致):
 *   [0] 机体俯仰角 theta_b, rad
 *   [1] 俯仰角速度 theta_b_dot, rad/s
 *   [2] 底盘速度 s_dot, m/s
 *   [3] 左腿虚拟力 F_l, N (正=外撑)
 *   [4] 右腿虚拟力 F_r, N
 *   [5] 左轮力矩 Tw_l, N·m
 *   [6] 右轮力矩 Tw_r, N·m
 *   [7] 左腿摆矩 M_l, N·m
 *   [8] 右腿摆矩 M_r, N·m
 *   [9] 平均腿长 l_avg, m
 *   [10] 左腿估计支撑力 support_L, N
 *   [11] 右腿估计支撑力 support_R, N
 *
 * 参考车的 KNN 模型用 Z-score 归一化 + K=5 投票, 置信度 >= 0.75 判离地;
 * 但它的特征符号/单位与本车不同, 且第 10 维在模型里是退化常量, 不能直接
 * 搬过来。本车模型用 tools/train_liftoff_knn.py 从实测数据训练生成
 * liftoff_knn_model.h; 未训练时 LIFTOFF_KNN_ENABLE=0, 恒返回 0.
 * HOST_SIM 构建可定义 LIFTOFF_KNN_SIM_MODEL, 使用仿真采集训练的
 * liftoff_knn_model_sim.h, 不改动实车模型头文件。
 */
#ifndef CHASSIS_LIFTOFF_KNN_H
#define CHASSIS_LIFTOFF_KNN_H

#include <stdint.h>

#define LIFTOFF_KNN_FEATURES 12
#ifndef LIFTOFF_KNN_CONFIRM_SAMPLES
#define LIFTOFF_KNN_CONFIRM_SAMPLES 2U /* 50 Hz 连续命中确认, 抑制单拍瞬态误检 */
#endif
#ifndef LIFTOFF_KNN_SUPPORT_GATE_RATIO
/* 支撑力门控: 两轮支撑力均低于 0.2*单腿静载才允许 KNN 报离地,
 * 防止地面加减速/起步瞬态被 10 维特征误判为腾空。 */
#define LIFTOFF_KNN_SUPPORT_GATE_RATIO 0.2f
#endif

/** @brief 归一化 + KNN 投票, 返回离地置信度 0..1 */
float LiftoffKnn_Confidence(const float features[LIFTOFF_KNN_FEATURES]);

/** @brief 置信度 >= 阈值时为离地 */
uint8_t LiftoffKnn_Detect(const float features[LIFTOFF_KNN_FEATURES]);

#endif /* CHASSIS_LIFTOFF_KNN_H */
