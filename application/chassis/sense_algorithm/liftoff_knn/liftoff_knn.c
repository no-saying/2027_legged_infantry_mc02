/**
 * @file liftoff_knn.c
 * @brief 离地检测 KNN 引擎 (模型由 tools/train_liftoff_knn.py 生成)
 */
#include "liftoff_knn.h"
#if defined(LIFTOFF_KNN_SIM_MODEL)
/* 仿真基础模型: 由 tools/chassis_model/collect_liftoff_sim.py + train_liftoff_knn.py
 * 生成, 只用于 HOST_SIM 构建, 不替代实车模型头文件。 */
#include "liftoff_knn_model_sim.h"
#else
#include "liftoff_knn_model.h"
#endif

float LiftoffKnn_Confidence(const float features[LIFTOFF_KNN_FEATURES])
{
#if LIFTOFF_KNN_ENABLE && !defined(LIFTOFF_KNN_DISABLE)
    float norm[LIFTOFF_KNN_FEATURES];
    float best_dist[LIFTOFF_KNN_K];
    int best_label[LIFTOFF_KNN_K];
    int i, j, positive = 0;

    for (i = 0; i < LIFTOFF_KNN_FEATURES; ++i)
        norm[i] = (features[i] - liftoff_knn_mean[i]) / liftoff_knn_std[i];

    for (i = 0; i < LIFTOFF_KNN_K; ++i)
    {
        best_dist[i] = 1.0e18f;
        best_label[i] = 0;
    }
    for (i = 0; i < LIFTOFF_KNN_SAMPLES; ++i)
    {
        float dist = 0.0f;
        for (j = 0; j < LIFTOFF_KNN_FEATURES; ++j)
        {
            float d = norm[j] - liftoff_knn_train[i][j];
            dist += d * d;
        }
        if (dist < best_dist[LIFTOFF_KNN_K - 1])
        {
            int label = (int)liftoff_knn_train[i][LIFTOFF_KNN_FEATURES];
            int pos = LIFTOFF_KNN_K - 1;
            while (pos > 0 && dist < best_dist[pos - 1])
            {
                best_dist[pos] = best_dist[pos - 1];
                best_label[pos] = best_label[pos - 1];
                --pos;
            }
            best_dist[pos] = dist;
            best_label[pos] = label;
        }
    }
    for (i = 0; i < LIFTOFF_KNN_K; ++i)
        if (best_label[i] == 1)
            ++positive;
    return (float)positive / (float)LIFTOFF_KNN_K;
#else
    (void)features;
    return 0.0f;
#endif
}

uint8_t LiftoffKnn_Detect(const float features[LIFTOFF_KNN_FEATURES])
{
    return LiftoffKnn_Confidence(features) >= LIFTOFF_KNN_THRESHOLD ? 1U : 0U;
}
