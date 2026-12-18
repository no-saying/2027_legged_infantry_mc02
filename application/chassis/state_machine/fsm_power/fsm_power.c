/**
 * @file fsm_power.c
 * @brief 电源状态机
 */
#include "fsm_power.h"

void FsmPower_Init(FsmPower_t *p)
{
    if (p == 0)
        return;
    p->state = CHASSIS_MODE_DEAD;
    p->timer = 0.0f;
    p->last_ms = 0U;
    p->timing_init = 0U;
    p->initialized = 1U;
}

ChassisMode_e FsmPower_Step(FsmPower_t *p, uint8_t healthy, uint8_t forced,
                            float dt, uint32_t now_ms, ChassisMode_e current)
{
    uint32_t elapsed;
    (void)dt;

    if (p == 0)
        return CHASSIS_MODE_DEAD;
    if (!p->initialized)
        FsmPower_Init(p);
    if (!p->timing_init)
    {
        p->last_ms = now_ms;
        p->timing_init = 1U;
    }
    /* 用真实毫秒差累加；每拍立即返回，不等待稳定期结束。 */
    elapsed = now_ms - p->last_ms;
    p->last_ms = now_ms;

    if (forced || !healthy)
    {
        p->state = CHASSIS_MODE_DEAD;
        p->timer = 0.0f;
        return p->state;
    }

    if (p->state == CHASSIS_MODE_DEAD)
    {
        /* 失能期间只要重新检测到 healthy 就进入 Resurrection,
         * 100 ms 稳定期在 Resurrection 里跨拍连续计时。 */
        p->state = CHASSIS_MODE_RESURRECTION;
        p->timer = 0.0f;
    }
    else if (p->state == CHASSIS_MODE_RESURRECTION)
    {
        p->timer += (float)elapsed;
        if (p->timer >= (float)FSM_POWER_RESURRECT_MS)
        {
            p->state = CHASSIS_MODE_MATURE;
            p->timer = 0.0f;
        }
    }
    else if (current == CHASSIS_MODE_DEAD || current == CHASSIS_MODE_RESURRECTION)
    {
        /* 正常模式下保持 Working */
        p->state = CHASSIS_MODE_MATURE;
    }

    return p->state;
}
