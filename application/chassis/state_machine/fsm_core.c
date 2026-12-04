/**
 * @file fsm_core.c
 * @brief 状态机核心
 */
#include "fsm_core.h"
#include "chassis_config.h"
#include <string.h>

static uint8_t is_atomic(ChassisMode_e mode)
{
    return (mode == CHASSIS_MODE_RECOVERY || mode == CHASSIS_MODE_JUMP ||
            mode == CHASSIS_MODE_FLIGHT || mode == CHASSIS_MODE_STEP) ? 1U : 0U;
}

static void enter_mode(FsmCore_t *fsm, ChassisCtx_t *ctx,
                       const ChassisDetect_t *detect, ChassisMode_e mode)
{
    switch (mode)
    {
    case CHASSIS_MODE_MATURE:
        FsmMature_Enter(&fsm->mature, ctx);
        break;
    case CHASSIS_MODE_RECOVERY:
        FsmRecovery_Enter(&fsm->recovery, ctx);
        break;
    case CHASSIS_MODE_JUMP:
        FsmJump_Enter(&fsm->jump, ctx);
        break;
    case CHASSIS_MODE_FLIGHT:
        FsmFlight_Enter(&fsm->flight, ctx);
        break;
    case CHASSIS_MODE_STEP:
        FsmStep_Enter(&fsm->step, ctx,
                      (detect != 0) ? detect->step_type : CHASSIS_STEP_ONESTEP);
        break;
    default:
        break;
    }
}

void FsmCore_Init(FsmCore_t *fsm)
{
    if (fsm == 0)
        return;
    memset(fsm, 0, sizeof(*fsm));
    FsmPower_Init(&fsm->power);
    FsmMature_Enter(&fsm->mature, 0);
    FsmRecovery_Enter(&fsm->recovery, 0);
    FsmJump_Enter(&fsm->jump, 0);
    FsmFlight_Enter(&fsm->flight, 0);
    FsmStep_Enter(&fsm->step, 0, CHASSIS_STEP_ONESTEP);
    fsm->estop = 0U;
    fsm->mode = CHASSIS_MODE_DEAD;
    fsm->mode_time = 0.0f;
    fsm->initialized = 1U;
}

void FsmCore_RequestEstop(FsmCore_t *fsm, uint8_t estop)
{
    if (fsm == 0)
        return;
    fsm->estop = estop ? 1U : 0U;
    /* 操作手按急停即视为对超时锁的确认, 清除后可通过 E,0 恢复 */
    if (fsm->estop)
        fsm->overtime = 0U;
}

ChassisMode_e FsmCore_Mode(const FsmCore_t *fsm)
{
    return (fsm != 0 && fsm->initialized) ? fsm->mode : CHASSIS_MODE_DEAD;
}

void FsmCore_Step(FsmCore_t *fsm, ChassisCtx_t *ctx,
                  const ChassisDetect_t *detect, uint8_t healthy, float dt)
{
    ChassisMode_e mode, target;
    uint8_t forced, done = 0;

    if (fsm == 0 || ctx == 0 || detect == 0)
        return;
    if (!fsm->initialized)
        FsmCore_Init(fsm);
    if (dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;

    mode = ctx->mode;

    /* 特殊动作硬超时 (PDF 11.5), 超时锁存后强制失能, 直到操作手急停确认 */
    {
        uint32_t limit_ms = 0U;
        switch (mode)
        {
        case CHASSIS_MODE_FLIGHT:   limit_ms = CFG_TIMEOUT_FLIGHT_MS;   break;
        case CHASSIS_MODE_JUMP:     limit_ms = CFG_TIMEOUT_JUMP_MS;     break;
        case CHASSIS_MODE_STEP:     limit_ms = CFG_TIMEOUT_STEP_MS;     break;
        case CHASSIS_MODE_RECOVERY: limit_ms = CFG_TIMEOUT_RECOVERY_MS; break;
        default: break;
        }
        if (limit_ms != 0U && fsm->mode_time * 1000.0f >= (float)limit_ms)
            fsm->overtime = 1U;
    }

    forced = (fsm->estop || fsm->overtime ||
              detect->fault == FAULT_DEAD ||
              detect->fault == FAULT_DANGEROUS ||
              detect->fault == FAULT_OVER_TURN) ? 1U : 0U;

    /* 第一层: 电源状态 */
    target = FsmPower_Step(&fsm->power, healthy, forced, dt, mode);

    if (forced)
    {
        target = CHASSIS_MODE_DEAD;
    }
    else if (mode == CHASSIS_MODE_DEAD || mode == CHASSIS_MODE_RESURRECTION)
    {
        /* 由电源层决定 */
    }
    else if (is_atomic(mode))
    {
        /* 原子动作锁: 只允许自身 Return 或强制打断 */
        switch (mode)
        {
        case CHASSIS_MODE_RECOVERY:
            done = (uint8_t)FsmRecovery_Step(&fsm->recovery, ctx, detect, dt);
            break;
        case CHASSIS_MODE_JUMP:
            done = (uint8_t)FsmJump_Step(&fsm->jump, ctx, detect, dt);
            break;
        case CHASSIS_MODE_FLIGHT:
            done = (uint8_t)FsmFlight_Step(&fsm->flight, ctx, detect, dt);
            break;
        case CHASSIS_MODE_STEP:
            done = (uint8_t)FsmStep_Step(&fsm->step, ctx, detect, dt);
            break;
        default:
            break;
        }
        target = done ? CHASSIS_MODE_MATURE : mode;
    }
    else
    {
        /* Mature 下的优先级仲裁: Jump > Flight > Step > 手动 */
        target = CHASSIS_MODE_MATURE;
        if (detect->need_jump && detect->jump_allowed)
            target = CHASSIS_MODE_JUMP;
        else if (detect->need_flight)
            target = CHASSIS_MODE_FLIGHT;
        else if (detect->need_step && detect->step_allowed)
            target = CHASSIS_MODE_STEP;
    }

    /* 状态转移 */
    if (target != mode)
    {
        ctx->last_last_mode = ctx->last_mode;
        ctx->last_mode = mode;
        ctx->mode = target;
        fsm->mode = target;
        fsm->mode_time = 0.0f;
        enter_mode(fsm, ctx, detect, target);
    }
    else
    {
        fsm->mode_time += dt;
        if (mode == CHASSIS_MODE_MATURE)
            FsmMature_Step(&fsm->mature, ctx, detect, dt);
    }

}
