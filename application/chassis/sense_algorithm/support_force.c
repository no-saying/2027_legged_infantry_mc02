/**
 * @file support_force.c
 * @brief 支持力估计
 */
#include "support_force.h"
#include <math.h>

void SupportForce_Update(const JointState_t *joints, SupportForce_t *out)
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
        th = leg->swing;
        if (l < 0.05f)
            return;

        /* 虚拟力竖直分量; 第二项为摆矩对轮心的竖直投影 */
        out->force[side] = leg->force_l * cosf(th)
                         + leg->moment_theta * sinf(th) / l;
    }

    total = out->force[0] + out->force[1];
    if (fabsf(total) > 1.0e-3f)
        out->ltr = (out->force[0] - out->force[1]) / total;
    out->valid = 1U;
}
