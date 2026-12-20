/**
 * @file work_mode.h
 * @brief 并行维度: 工作模式 (文档 13.11)
 *
 * Depart (分离, 绝对航向) / Follow (跟随云台) / Gyro (小陀螺, 固定角速度绝对航向)。
 * 与控制模式正交: 只决定航向参考的来源, 不改变子状态机。
 * 台架阶段默认 Depart；航向积分由 Mature 使用最终角速度参考执行。
 */
#ifndef CHASSIS_WORK_MODE_H
#define CHASSIS_WORK_MODE_H

#include "chassis_def.h"

typedef struct
{
    ChassisWorkMode_e mode;    /* 当前工作模式 */
    ChassisWorkMode_e last_mode; /* 上一工作模式，Recovery Return 同步置 Depart */
    ChassisWorkMode_e request; /* Ozone/USB 可写的请求 (非 const 全局) */
    float yaw_ref;             /* 绝对航向参考 (仅 Follow/Gyro 维护) */
    uint8_t initialized;
} ChassisWorkMode_t;

/* 非 static: Ozone 可直接修改 chassis_work_mode.request */
extern ChassisWorkMode_t chassis_work_mode;

void WorkMode_Init(void);
void WorkMode_ResetDepart(ChassisCtx_t *ctx);

/* 每拍调用 (1 kHz): 处理切换并按模式维护 yaw_ref / yaw_rate_ref。
 * offset_angle: 底盘相对云台归中位置的夹角 (cmd.offset_angle);
 * wz_cmd: 操作手/导航的旋转指令。 */
void WorkMode_Update(ChassisCtx_t *ctx, float offset_angle, float wz_cmd, float dt);

#endif /* CHASSIS_WORK_MODE_H */
