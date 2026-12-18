/**
 * @file power_model.h
 * @brief 底盘功率模型：文档第 12 章 6 项模型与附录 12 项完整模型
 *
 * 6 项稳态模型（P[W], v[m/s], omega[rad/s]）：
 *   P = c0 + c5*|v| + c6*|omega| + c7*v^2 + c8*omega^2 + c11*|v*omega|
 *
 * 12 项完整模型（附录）额外包含加速度项 a=dv/dt, alpha=domega/dt：
 *   P = c0 + c1*v*a + c2*omega*alpha + c3*a^2 + c4*alpha^2
 *       + c5*|v| + c6*|omega| + c7*v^2 + c8*omega^2
 *       + c9*|a| + c10*|alpha| + c11*|v*omega|
 *
 * 当前默认系数来自参考文档附录，仅作为占位初始值；实车辨识完成后通过
 * PowerModel_Set6() 写入新的 6 项系数（或直接在 power_model.c 更新默认表）。
 */
#ifndef CHASSIS_POWER_MODEL_H
#define CHASSIS_POWER_MODEL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float c0;   /* 常数项 W */
    float c5;   /* |v| 项 W/(m/s) */
    float c6;   /* |omega| 项 W/(rad/s) */
    float c7;   /* v^2 项 W/(m/s)^2 */
    float c8;   /* omega^2 项 W/(rad/s)^2 */
    float c11;  /* |v*omega| 项 W/((m/s)*(rad/s)) */
} PowerModel6_t;

typedef struct
{
    float c0;
    float c1;
    float c2;
    float c3;
    float c4;
    float c5;
    float c6;
    float c7;
    float c8;
    float c9;
    float c10;
    float c11;
} PowerModel12_t;

void PowerModel_Init(void);

/* 取默认 6 项/12 项模型（包含占位系数）。 */
void PowerModel_GetDefault6(PowerModel6_t *out);
void PowerModel_GetDefault12(PowerModel12_t *out);

/* 校验并设置当前 6 项模型。所有系数必须有限且非负；成功返回 0。 */
int PowerModel_Set6(const PowerModel6_t *model);
void PowerModel_Get6(PowerModel6_t *out);

/* 预测功率，单位 W。 */
float PowerModel_Predict6(const PowerModel6_t *model, float v, float omega);
float PowerModel_Predict12(const PowerModel12_t *model,
                           float v, float omega, float a, float alpha);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_POWER_MODEL_H */
