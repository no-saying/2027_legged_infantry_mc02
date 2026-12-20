/**
 * @file work_mode.c
 * @brief 工作模式 (文档 13.11)
 */
#include "work_mode.h"
#include <math.h>

#define WORK_FOLLOW_RATE_GAIN 4.0f  /* 1/s, 相对角误差 -> 底盘偏航角速度前馈 */
#define WORK_FOLLOW_RATE_MAX  3.0f  /* rad/s, 跟随前馈限幅 */
#define WORK_GYRO_RATE_RADPS  3.0f  /* rad/s, 小陀螺恒定自转角速度 (不随摇杆大小变化) */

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
         * 实测安装符号下, 允许的底盘航向修正为 target - offset_angle;
         * 若取反会形成正反馈, 把底盘一路转到 ±π 掉头对齐。
         * 另加比例偏航角速度前馈加快跟随, 限幅防止与防翻/转向预算冲突。 */
        {
            float target = 0.0f;
            float delta_chassis;
            if (offset_angle > 1.57079633f)
                target = 3.14159265f;
            else if (offset_angle < -1.57079633f)
                target = -3.14159265f;
            /* offset_angle = 云台相对底盘的 yaw (逆时针为正). 底盘逆时针
             * 转 delta 会让相对角减少 delta, 所以要消除 offset 到 target
             * 需底盘转 offset - target. 之前写反成 target - offset 会在
             * 90° 阈值附近反向推, 表现为跟随卡在差 90°. */
            delta_chassis = offset_angle - target;
            delta_chassis = wrap_pi(delta_chassis);
            w->yaw_ref = wrap_pi(ctx->state.phi + delta_chassis);
            ctx->ref.yaw_rate_ref = delta_chassis * WORK_FOLLOW_RATE_GAIN;
            if (ctx->ref.yaw_rate_ref > WORK_FOLLOW_RATE_MAX)
                ctx->ref.yaw_rate_ref = WORK_FOLLOW_RATE_MAX;
            if (ctx->ref.yaw_rate_ref < -WORK_FOLLOW_RATE_MAX)
                ctx->ref.yaw_rate_ref = -WORK_FOLLOW_RATE_MAX;
            ctx->ref.yaw_ref = w->yaw_ref;
        }
        break;

    case CHASSIS_WORK_GYRO:
        /* 小陀螺模式只做原地自转，不支持前后移动: 屏蔽平移速度指令，
         * 忽略摇杆大小，以固定角速度持续自转。
         * Mature 速度整形会按限加速度把现有速度收回到 0。 */
        ctx->command.speed = 0.0f;
        /* 原始角速度先交给 Mature 防翻/降额；积分使用最终执行参考。 */
        w->yaw_ref = ctx->ref.yaw_ref;
        ctx->ref.yaw_rate_ref = WORK_GYRO_RATE_RADPS;
        break;

    case CHASSIS_WORK_DEPART:
    default:
        ctx->ref.yaw_rate_ref = wz_cmd;
        break;
    }

    ctx->work_mode = w->mode;
}
