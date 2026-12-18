/**
 * @file work_mode.c
 * @brief 工作模式 (文档 13.11)
 */
#include "work_mode.h"
#include <math.h>

ChassisWorkMode_t chassis_work_mode;

static float wrap_pi(float a)
{
    while (a > 3.14159265f) a -= 6.28318531f;
    while (a < -3.14159265f) a += 6.28318531f;
    return a;
}

void WorkMode_Init(void)
{
    chassis_work_mode.mode = CHASSIS_WORK_DEPART;
    chassis_work_mode.last_mode = CHASSIS_WORK_DEPART;
    chassis_work_mode.request = CHASSIS_WORK_DEPART;
    chassis_work_mode.yaw_ref = 0.0f;
    chassis_work_mode.initialized = 1U;
}

void WorkMode_ResetDepart(ChassisCtx_t *ctx)
{
    WorkMode_Init();
    if (ctx == 0)
        return;
    chassis_work_mode.yaw_ref = ctx->state.phi;
    ctx->work_mode = CHASSIS_WORK_DEPART;
    ctx->ref.yaw_ref = ctx->state.phi;
    ctx->ref.yaw_rate_ref = 0.0f;
}

void WorkMode_Update(ChassisCtx_t *ctx, float offset_angle, float wz_cmd, float dt)
{
    ChassisWorkMode_t *w = &chassis_work_mode;

    if (ctx == 0)
        return;
    if (!w->initialized)
        WorkMode_Init();
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;

    /* 只在平衡/恢复阶段允许切换工作模式 (文档 13.11) */
    if (w->request != w->mode &&
        (ctx->mode == CHASSIS_MODE_MATURE || ctx->mode == CHASSIS_MODE_RECOVERY))
    {
        w->last_mode = w->mode;
        w->mode = w->request;
        w->yaw_ref = ctx->state.phi;
        ctx->ref.yaw_rate_ref = 0.0f;
        ctx->ref.yaw_ref = w->yaw_ref;
    }
    if (!isfinite(offset_angle))
        offset_angle = 0.0f;
    if (!isfinite(wz_cmd))
        wz_cmd = 0.0f;

    switch (w->mode)
    {
    case CHASSIS_WORK_FOLLOW:
        /* 底盘跟随云台: 相对角 offset_angle 收到最近的中立位 (0/±π)。
         * 正负号取决于安装方向, 台架标定时用 WORK_MODE_OFFSET_SIGN 修正。 */
        {
            const float sign = 1.0f;
            float target = 0.0f;
            if (offset_angle > 1.57079633f)
                target = 3.14159265f;
            else if (offset_angle < -1.57079633f)
                target = -3.14159265f;
            w->yaw_ref = wrap_pi(ctx->state.phi + sign * (target - offset_angle));
            ctx->ref.yaw_rate_ref = 0.0f;
            ctx->ref.yaw_ref = w->yaw_ref;
        }
        break;

    case CHASSIS_WORK_GYRO:
        /* 原始角速度先交给 Mature 防翻/降额；积分使用最终执行参考。 */
        w->yaw_ref = ctx->ref.yaw_ref;
        ctx->ref.yaw_rate_ref = wz_cmd;
        break;

    case CHASSIS_WORK_DEPART:
    default:
        ctx->ref.yaw_rate_ref = wz_cmd;
        break;
    }

    ctx->work_mode = w->mode;
}
