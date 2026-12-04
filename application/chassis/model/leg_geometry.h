/**
 * @file leg_geometry.h
 * @brief 腿长相关的几何/惯量拟合与三角形夹角
 *
 * 对应 PDF:
 *   7.1  l -> l_b(l), l_w(l), I_leg(l) 的 poly3 拟合
 *   3.6  phi_w / phi_b 由余弦定理 (式 5-6)
 *
 * 系数由 tools/chassis_model/generate_model.py 从 MJCF 扫描拟合,
 * 输出在 model_generated.h, 禁止手改。
 */
#ifndef CHASSIS_LEG_GEOMETRY_H
#define CHASSIS_LEG_GEOMETRY_H

#include "chassis_def.h"

typedef struct
{
    float length;  /* l, m */
    float lb;      /* 髋关节 -> 腿质心距离, m */
    float lw;      /* 轮心 -> 腿质心距离, m */
    float ileg;    /* 腿绕横向轴(过质心)转动惯量, kg·m^2 */
    float phi_b;   /* 髋-腿质心连线与腿长夹角, rad */
    float phi_w;   /* 轮心-腿质心连线与腿长夹角, rad */
} LegGeometry_t;

void LegGeometry_Init(void);

float LegGeometry_Lb(float length);
float LegGeometry_Lw(float length);
float LegGeometry_Ileg(float length);

/**
 * @brief 计算一侧腿的全部几何量
 * @return 0 成功, -1 腿长/三角形非法
 */
int LegGeometry_Eval(float length, LegGeometry_t *out);

#endif /* CHASSIS_LEG_GEOMETRY_H */
