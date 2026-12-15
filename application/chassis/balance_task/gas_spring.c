/**
 * @file gas_spring.c
 * @brief 气弹簧静态补偿表 (2026-12-15 台架辨识, 右腿, 0°摆角为主)
 *
 * 数据: doc/bench_data/right_full200_20261215b.csv + right_full220_20261215d.csv
 * 处理: 电机力矩 -> 主动力矩 -> J^T 反解得到 (F_l, M_theta)，再用
 *       LegGravityFeedforward(load=0) 扣除腿自重；压缩与回伸支路取中点
 *       得到静态力 F_static(L)（已抵消摩擦/滞回）。
 * 说明:
 *   - 摆角依赖很小 (0/±10/±20° 同腿长相差约 2~5 N)，暂按一维 F(L) 处理;
 *   - 右腿台架拟合, 左右腿共用: 左腿台架对比 220~320 mm 静态中线差
 *     <=1.7 N, 340 mm 约 3.9 N (相对 15~25 N 滞回带可忽略);
 *   - M_spring 实测平均约 -1 N·m 量级, 暂置 0;
 *   - 200 mm 点为外推 (回伸支路只测到 220 mm);
 *   - 100~200 mm 无台架数据 (短腿区力矩/粘滑受限), 按 200~220 mm 段斜率
 *     (1.029 N/mm) 线性外推到运动学下限 100 mm; 上车前需回测确认;
 *   - 表外钳位到全腿长端点 [0.100, 0.340];
 *   - 正 = 帮助外伸 (与 leg_length_ctrl 的 -spring_ff 用法一致)。
 *
 * GAS_SPRING_ENABLE 已标定启用 (2026-12-15); 置 0 可退回无补偿。
 */
#include "gas_spring.h"
#include <math.h>

#ifndef GAS_SPRING_ENABLE
#define GAS_SPRING_ENABLE 1
#endif

#if GAS_SPRING_ENABLE
/* 腿长 (m, 升序) 与静态等效力 (N, 正=帮助外伸) */
static const float gs_len_m[] = {
    0.100f, 0.120f, 0.140f, 0.160f, 0.180f, 0.200f,
    0.220f, 0.240f, 0.260f, 0.280f, 0.300f, 0.320f, 0.340f
};
static const float gs_force_l_n[] = {
    198.8296f, 178.2490f, 157.6684f, 137.0878f, 116.5072f, 95.9266f,
    75.3460f, 68.9752f, 59.9266f, 44.2333f, 21.9004f, -3.0950f, -22.8035f
};
#define GS_TABLE_N ((int)(sizeof(gs_len_m) / sizeof(gs_len_m[0])))

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static float gas_spring_table(float length)
{
    int i;
    float l = clampf(length, gs_len_m[0], gs_len_m[GS_TABLE_N - 1]);
    for (i = 0; i < GS_TABLE_N - 1; ++i)
    {
        if (l <= gs_len_m[i + 1])
        {
            float span = gs_len_m[i + 1] - gs_len_m[i];
            float t = (span > 1.0e-9f) ? (l - gs_len_m[i]) / span : 0.0f;
            return gs_force_l_n[i] + t * (gs_force_l_n[i + 1] - gs_force_l_n[i]);
        }
    }
    return gs_force_l_n[GS_TABLE_N - 1];
}
#endif

void GasSpring_Eval(float length, float swing_world, GasSpring_t *out)
{
    if (out == 0)
        return;
    out->force_l = 0.0f;
    out->moment_theta = 0.0f;
    (void)length;
    (void)swing_world;
#if GAS_SPRING_ENABLE
    if (!isfinite(length))
        return;
    out->force_l = gas_spring_table(length);
#endif
}
