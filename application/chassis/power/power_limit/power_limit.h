/**
 * @file power_limit.h
 * @brief 底盘功率限制：文档 12.2 可用功率、12.3 降额系数 λ、12.4 使能条件
 *
 * 流程：
 *   1. 由功率模型按当前实测 (v, omega) 预测稳态功率 P_pred；
 *   2. 由裁判功率上限、超级电容剩余能量、工况模式计算本拍允许功率 P_max；
 *   3. 若 P_pred > P_max，对速度指令同比例缩放 lambda，使 P(lambda*v, lambda*omega)=P_max；
 *   4. 调用方把 lambda 同时乘到平移速度和旋转速度指令上。
 */
#ifndef CHASSIS_POWER_LIMIT_H
#define CHASSIS_POWER_LIMIT_H

#include "power_model.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 文档 12.2 参数（可用宏在编译期覆盖） */
#ifndef POWER_LIMIT_E_CONV_PCT
#define POWER_LIMIT_E_CONV_PCT 50.0f      /* 超电剩余能量收敛工作点 % */
#endif
#ifndef POWER_LIMIT_K_SLOPE
#define POWER_LIMIT_K_SLOPE 2.5f          /* 能量比例控制斜率 W/% */
#endif
#ifndef POWER_LIMIT_P_MIN_RATIO
#define POWER_LIMIT_P_MIN_RATIO 0.7f      /* 最低允许功率 = 0.7*裁判上限 */
#endif
#ifndef POWER_LIMIT_OVERSHOOT_NORMAL_W
#define POWER_LIMIT_OVERSHOOT_NORMAL_W 100.0f /* 常规允许超发量 W */
#endif
#ifndef POWER_LIMIT_OVERSHOOT_ACCEL_W
#define POWER_LIMIT_OVERSHOOT_ACCEL_W 150.0f  /* 加速模式允许超发量 W */
#endif
#ifndef POWER_LIMIT_OVERSHOOT_GYRO_W
#define POWER_LIMIT_OVERSHOOT_GYRO_W 70.0f    /* 小陀螺模式允许超发量 W */
#endif
#ifndef POWER_LIMIT_DANGER_ENERGY_J
#define POWER_LIMIT_DANGER_ENERGY_J 5.0f  /* 危险缓冲能量线 J */
#endif
#ifndef POWER_LIMIT_DEFAULT_REFEREE_W
#define POWER_LIMIT_DEFAULT_REFEREE_W 90.0f /* 无裁判数据时的兜底上限 W */
#endif
#ifndef POWER_LIMIT_RK_MODEL_TIMEOUT_MS
#define POWER_LIMIT_RK_MODEL_TIMEOUT_MS 5000U /* RK 模型心跳超时后退回本地默认模型 */
#endif

typedef enum
{
    POWER_LIMIT_MODE_NORMAL = 0, /* 常规：超发 +100W */
    POWER_LIMIT_MODE_ACCEL,      /* 加速：超发 +150W */
    POWER_LIMIT_MODE_GYRO        /* 小陀螺：超发 +70W */
} PowerLimitMode_e;

typedef struct
{
    float v;                 /* 实测前进速度 m/s */
    float omega;             /* 实测偏航角速度 rad/s */
    float power_limit_w;     /* 裁判系统功率上限 W；<=0 时使用兜底值 */
    float supercap_energy_pct; /* 超电剩余能量百分比 0..100 */
    float buffer_energy_j;   /* 裁判 buffer_energy (J)；buffer_energy_valid=0 时忽略 */
    uint8_t energy_valid;    /* 是否有有效超电能量；无效时按 E_conv 处理 */
    uint8_t buffer_energy_valid; /* 是否有有效 buffer_energy 数据 */
    PowerLimitMode_e mode;
    uint8_t allow_derate;    /* 姿态正常/允许降额；0 时 lambda 强制为 1 */
} PowerLimitInput_t;

typedef struct
{
    float lambda;            /* 降额系数 [0,1] */
    float p_pred;            /* 当前模型预测功率 W */
    float p_max;             /* 本拍允许稳态功率 W */
    float p_referee;         /* 使用的裁判上限 W */
    uint8_t limited;         /* 1 = 发生了降额 */
    uint8_t danger_zero;     /* 1 = 触发危险能量线 Pmax=0 */
    uint8_t valid;           /* 1 = 输出有效 */
    uint8_t model_from_rk;   /* 1 = 当前使用 RK 下发模型；0 = 本地默认/本地写入 */
    uint8_t model_fallback;  /* 1 = 已发生模型/输入退化回退 */
} PowerLimitOutput_t;

/* 初始化全局默认模型及最近一次输出。 */
void PowerLimit_Init(void);

/* 本地写入/更新功率模型（辨识后写入固件使用）。 */
int PowerLimit_SetModel(const PowerModel6_t *model);
void PowerLimit_GetModel(PowerModel6_t *model);
/* RK3568 通过 POWER_MODEL 下发的模型；参数非法时拒绝并保留当前模型。 */
int PowerLimit_SetModelFromRk(const PowerModel6_t *model, uint32_t now_ms);
/* 退回本地默认占位模型。 */
void PowerLimit_UseDefaultModel(void);
/* 周期调用（传入毫秒时基）：RK 模型长时间无有效更新时自动退回默认模型。 */
void PowerLimit_Tick(uint32_t now_ms);
/* 当前是否处于本地默认/退化模型。 */
uint8_t PowerLimit_IsModelFallback(void);

/* 文档式降额系数求解：给定模型和当前速度、允许功率 P_max。 */
float PowerLimit_ComputeLambda(const PowerModel6_t *model,
                               float v, float omega, float p_max);

/* 计算一拍的可用功率与降额系数（使用全局模型）。 */
void PowerLimit_Evaluate(const PowerLimitInput_t *in, PowerLimitOutput_t *out);

/* 同上，并记录为最近一次输出，供 chassis_power_control/UI 读取。 */
void PowerLimit_Step(const PowerLimitInput_t *in, PowerLimitOutput_t *out);
void PowerLimit_GetLast(PowerLimitOutput_t *out);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_POWER_LIMIT_H */
