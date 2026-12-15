/**
 * @file support_force.c
 * @brief 支持力估计
 */
#include "support_force.h"
#include "gas_spring.h"
#include <math.h>

void SupportForce_Update(const JointState_t *joints, float body_pitch,
                         SupportForce_t *out)
{
    float total;
    int side;

    if (out == 0)
        return;
    out->valid = 0U;
    out->force[0] = out->force[1] = 0.0f;
    out->ltr = 0.0f;
    if (joints == 0)
        return;

    for (side = 0; side < CHASSIS_LEG_NUM; side++)
    {
        const LegState_t *leg = &joints->leg[side];
        float l, th;

        if (!leg->valid || !isfinite(leg->force_l) || !isfinite(leg->moment_theta))
            return;
        l = leg->length;
        th = leg->swing - body_pitch; /* 虚拟腿相对世界竖直的摆角 */
        if (l < 0.05f)
            return;

        /* 地面竖向力 N 对虚拟坐标的广义力: F_l = N cos(th_w),
         * M_theta = -N l sin(th_w) (见 leg_gravity_ff.h 推导).
         * 反过来解 N = F_l cos(th_w) - M_theta sin(th_w)/l.
         * 原实现用机体摆角且第二项取加号, 车体俯仰大时(如 -23°)
         * 严重低估 support; 电机力矩反馈还要加上气弹簧等效广义力,
         * 否则气弹簧补偿开启后电机大部分力矩在抵弹簧, support 为负. */
        {
            GasSpring_t gs;
            float fl, mt;
            GasSpring_Eval(l, th, &gs);
            fl = leg->force_l + gs.force_l;
            mt = leg->moment_theta + gs.moment_theta;
            if (fabsf(cosf(th)) < 0.2f)
                return;
            out->force[side] = fl * cosf(th)
                             - mt * sinf(th) / l;
        }
    }

    total = out->force[0] + out->force[1];
    if (fabsf(total) > 1.0e-3f)
        out->ltr = (out->force[0] - out->force[1]) / total;
    out->valid = 1U;
}
