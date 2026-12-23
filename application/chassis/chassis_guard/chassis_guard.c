/**
 * @file chassis_guard.c
 * @brief 大摆角/过死点保护判据 (从 chassis.c 拆出)
 *
 * 只负责维护 c->swing_recover 状态; 真正的回中输出在 chassis.c 调试/安全段。
 */
#include "chassis_guard.h"

void ChassisGuard_Update(Chassis_t *c)
{
    if (c == 0)
        return;

    /* Recovery owns its virtual inputs, finite-state checks and deadline.
     * A stale upright centering request must not replace its output later in
     * ChassisTask. Hardware OutputMap joint/motor limits still apply. */
    if (c->ctx.mode == CHASSIS_MODE_RECOVERY || c->fsm.recovery.active)
    {
        c->swing_recover = 0U;
        return;
    }

    {
        int bad = 0;      /* 进入回中的条件: 摆角过大 / 腿长越界 / 关节域外 */
        int settled = 1;  /* 退出回中的条件: 两腿都收到 |θ|<1°, 且状态有效 */
        int i;
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            const LegState_t *lg = &c->estimator.joints.leg[i];
            /* 非起身阶段: 只有摆角真的很大才进入"回中"。原来 6.9° 会在交接
             * 瞬间抢走输出, 30/33° 也会误触发; 放到 50°(0.8727 rad), 与
             * 75° 立即致命门限留足余量。正常平衡/行驶的摆角由 LQR 自己纠。 */
            if (!isfinite(lg->swing) ||
                (!c->fsm.recovery.active && fabsf(lg->swing) > 0.8727f))
                bad = 1;
            if (!isfinite(lg->swing) || fabsf(lg->swing) > 0.017f)
                settled = 0;
            if (!isfinite(lg->length) || lg->length < LEG_KIN_LEN_MIN - 0.010f ||
                lg->length > LEG_KIN_LEN_MAX + 0.010f)
            {
                bad = 1;
                settled = 0;
            }
        }
        /* 关节角拟合域 (右=0/1, 左=2/3, 余量 0.25 rad)。起身阶段整体屏蔽:
         * 起身从折叠位出发, 关节天然在域外; 由 OutputMap 的关节突变特判兜底。 */
        if (!c->fsm.recovery.active)
        {
            const float *q = c->estimator.joints.q_active;
            const float m = 0.25f;
            if (!isfinite(q[0]) || q[0] < 4.706f - m || q[0] > 7.015f + m ||
                !isfinite(q[1]) || q[1] < 1.126f - m || q[1] > 2.287f + m ||
                !isfinite(q[2]) || q[2] < -1.577f - m || q[2] > 0.731f + m ||
                !isfinite(q[3]) || q[3] < 1.066f - m || q[3] > 2.246f + m)
            {
                bad = 1;
                settled = 0;
            }
        }
        if (c->swing_recover)
        {
            if (settled)
                c->swing_recover = 0U;
        }
        else if (bad)
        {
            c->swing_recover = 1U;
        }
    }
    /* 判据结束 */
}
