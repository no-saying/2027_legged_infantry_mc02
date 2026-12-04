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
    p->initialized = 1U;
}

ChassisMode_e FsmPower_Step(FsmPower_t *p, uint8_t healthy, uint8_t forced,
                            float dt, ChassisMode_e current)
{
    if (p == 0)
        return CHASSIS_MODE_DEAD;
    if (!p->initialized)
        FsmPower_Init(p);
    if (dt <= 0.0f || dt > 0.1f)
        dt = 0.001f;

    if (forced || !healthy)
    {
        p->state = CHASSIS_MODE_DEAD;
        p->timer = 0.0f;
        return p->state;
    }

    if (p->state == CHASSIS_MODE_DEAD)
    {
        p->timer += dt;
        if (p->timer >= FSM_POWER_RESURRECT_TIME)
        {
            p->state = CHASSIS_MODE_RESURRECTION;
            p->timer = 0.0f;
        }
    }
    else if (p->state == CHASSIS_MODE_RESURRECTION)
    {
        p->timer += dt;
        if (p->timer >= FSM_POWER_RESURRECT_TIME)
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
