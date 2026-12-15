/**
 * @file liftoff_knn_model.h
 * @brief 离地 KNN 模型 (由 tools/train_liftoff_knn.py 生成, 不要手改)
 *
 * 当前未训练: ENABLE=0, 引擎恒返回 0 (不会误触发离地)。
 * 采集两组带标签数据后用工具重新生成:
 *   python3 tools/train_liftoff_knn.py --airborne air.csv --ground ground.csv \
 *       --out application/chassis/sense_algorithm/liftoff_knn_model.h
 */
#ifndef CHASSIS_LIFTOFF_KNN_MODEL_H
#define CHASSIS_LIFTOFF_KNN_MODEL_H

#define LIFTOFF_KNN_ENABLE 0
#define LIFTOFF_KNN_K 5
#define LIFTOFF_KNN_THRESHOLD 0.75f

#if LIFTOFF_KNN_ENABLE
#define LIFTOFF_KNN_SAMPLES 1
static const float liftoff_knn_mean[LIFTOFF_KNN_FEATURES] = {0};
static const float liftoff_knn_std[LIFTOFF_KNN_FEATURES] = {1};
static const float liftoff_knn_train[LIFTOFF_KNN_SAMPLES][LIFTOFF_KNN_FEATURES + 1] = {{0}};
#endif

#endif /* CHASSIS_LIFTOFF_KNN_MODEL_H */
