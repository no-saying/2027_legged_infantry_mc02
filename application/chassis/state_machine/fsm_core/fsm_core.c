/**
 * @file fsm_core.c
 * @brief 状态机核心
 */
#include "fsm_core.h"
#include "chassis_config.h"
#include <math.h>
#include <string.h>

static uint8_t is_atomic(ChassisMode_e mode)
{
    return (mode == CHASSIS_MODE_RECOVERY || mode == CHASSIS_MODE_JUMP ||
            mode == CHASSIS_MODE_FLIGHT || mode == CHASSIS_MODE_STEP) ? 1U : 0U;
}

static void enter_mode(FsmCore_t *fsm, ChassisCtx_t *ctx,
                       const ChassisDetect_t *detect, ChassisMode_e mode)
{
    /* 进入任何新动作都从满轮矩权限开始; 打滑降额只属于 Mature 稳态。 */
    if (fsm->mature.io.balance != 0)
        fsm->mature.io.balance->track_scale = 1.0f;
    switch (mode)
    {
    case CHASSIS_MODE_MATURE:
        /* Enter resets every return path, not only Recovery. */
        FsmMature_Enter(&fsm->mature, ctx);
        break;
    case CHASSIS_MODE_RECOVERY:
        /* 每次恢复都重新锁存平衡参考，不能沿用上一次接管的斜坡和积分。
         * 放在公共 FSM 层，硬件任务与主机验证使用同一入口语义。 */
        FsmMature_Reset(&fsm->mature);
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
    case CHASSIS_MODE_ZERO_FORCE:
        /* 仅零输出停机, 子状态清理由 ChassisClearControlState 在上升沿完成 */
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
    fsm->zero_force = 0U;
    fsm->recovery_request = 0U;
    fsm->step_request = 0U;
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

void FsmCore_RequestZeroForce(FsmCore_t *fsm, uint8_t zero_force)
{
    if (fsm == 0)
        return;
    fsm->zero_force = zero_force ? 1U : 0U;
}

void FsmCore_RequestRecovery(FsmCore_t *fsm)
{
    if (fsm == 0)
        return;
    fsm->recovery_request = 1U;
}

void FsmCore_RequestStep(FsmCore_t *fsm)
{
    if (fsm == 0)
        return;
    fsm->step_request = 1U;
}

ChassisMode_e FsmCore_Mode(const FsmCore_t *fsm)
{
    return (fsm != 0 && fsm->initialized) ? fsm->mode : CHASSIS_MODE_DEAD;
}

void FsmCore_SetControlEnabled(FsmCore_t *fsm, uint8_t enabled,
                               uint32_t tick, uint32_t now_ms)
{
    if (fsm == 0) return;
    fsm->recovery.io.armed = fsm->mature.io.armed =
        fsm->flight.io.armed = fsm->step.io.armed =
        fsm->jump.io.armed = enabled ? 1U : 0U;
    fsm->recovery.io.tick = fsm->mature.io.tick =
        fsm->flight.io.tick = fsm->step.io.tick = fsm->jump.io.tick = tick;
    fsm->recovery.io.now_ms = now_ms;
}

void FsmCore_Step(FsmCore_t *fsm, ChassisCtx_t *ctx,
                  const ChassisDetect_t *detect, uint8_t healthy, float dt,
                  uint32_t now_ms)
{
    ChassisMode_e mode, target;
    uint8_t forced, done = 0;
    uint8_t abnormal = 0U;
    uint8_t manual_step = 0U;

    if (fsm == 0 || ctx == 0 || detect == 0)
        return;
    if (!fsm->initialized)
        FsmCore_Init(fsm);
    if (dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;

    mode = ctx->mode;

    /* ---- 13.1(3): 特殊动作硬超时 (PDF 11.5) ---- */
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

    /* ---- 13.3 事件生成: 异常锁定 ---- */
    abnormal = (fsm->overtime ||
                detect->fault == FAULT_DEAD ||
                detect->fault == FAULT_DANGEROUS ||
                detect->fault == FAULT_OVER_TURN) ? 1U : 0U;
    if (abnormal)
    {
        fsm->abnormal_lock = 1U;
        fsm->abnormal_time = 0.0f;
    }
    else if (fsm->abnormal_lock)
    {
        /* 锁定必须保持 50 ms 才允许解除 (文档 13.3) */
        fsm->abnormal_time += dt;
        if (fsm->abnormal_time >= 0.050f)
        {
            fsm->abnormal_lock = 0U;
            fsm->abnormal_time = 0.0f;
        }
    }
    fsm->events.abnormal = fsm->abnormal_lock;
    /* 动作事件只在 Mature 下生成 (文档 13.3); 特种动作只能从 Mature 进入。
     * 台架老测法 (CHASSIS_FSM_SPECIAL_ACTIONS=0) 不生成, 状态机只做
     * 电源/急停/异常, 起身由 chassis.c 旧布局直接调度。 */
#if CHASSIS_FSM_SPECIAL_ACTIONS
    fsm->events.need_jump = (mode == CHASSIS_MODE_MATURE && detect->need_jump &&
                             detect->jump_allowed) ? 1U : 0U;
    if (detect->cross_bank[0] || detect->cross_bank[1])
        fsm->cross_bank_grace = 0.0f;
    else if (fsm->cross_bank_grace > 0.0f)
        fsm->cross_bank_grace -= dt;
    fsm->events.need_flight = (mode == CHASSIS_MODE_MATURE &&
                               (detect->need_flight || detect->liftoff) &&
                               !(detect->cross_bank[0] || detect->cross_bank[1]) &&
                               fsm->cross_bank_grace <= 0.0f &&
                               fsm->mature.land_tick == 0U) ? 1U : 0U;
    fsm->events.need_step = (mode == CHASSIS_MODE_MATURE && detect->need_step &&
                             detect->step_allowed) ? 1U : 0U;
#else
    fsm->events.need_jump = 0U;
    fsm->events.need_flight = 0U;
    fsm->events.need_step = 0U;
#endif

#if CHASSIS_FSM_SPECIAL_ACTIONS
    /* 遥控器手动上台阶请求: 仅在 Mature 控制相位且检测层允许时生效。 */
    manual_step = (fsm->step_request && detect->step_allowed &&
                   fsm->mature.phase == FSM_MATURE_CTRL) ? 1U : 0U;
#endif
    forced = (fsm->estop || fsm->events.abnormal) ? 1U : 0U;

    /* ---- 13.2 第一层: 电源状态 ---- */
    target = FsmPower_Step(&fsm->power, healthy, forced, dt, now_ms, mode);

    /* ---- 13.4/13.5 第二层: 仲裁与转移合法性 ---- */
    if (fsm->estop || fsm->events.abnormal)
    {
        /* Highest / Level1: 真急停/故障强制打断, 任何模式、任何子阶段。 */
        target = CHASSIS_MODE_DEAD;
    }
    else if (fsm->zero_force)
    {
        /* 遥控/RS ZERO_FORCE 硬停: 独立于故障 DEAD 的零输出状态。 */
        target = CHASSIS_MODE_ZERO_FORCE;
    }
    else if (target == CHASSIS_MODE_DEAD)
    {
        /* 电源层不健康 (IMU/电机离线) 返回 DEAD */
        target = CHASSIS_MODE_DEAD;
    }
    else if (mode == CHASSIS_MODE_DEAD || mode == CHASSIS_MODE_RESURRECTION ||
             mode == CHASSIS_MODE_ZERO_FORCE)
    {
#if CHASSIS_STANDUP_IN_RECOVERY
        /* 13.5(4): Dead -> Mature 必须经过 Recovery。
         * 架空/台架保护: 轮子全离地且姿态接近直立时不是倒地, 保持 DEAD,
         * 否则恢复环会在空中驱动腿 (架空姿态和倒地姿态在旧逻辑里一样)。
         * 至少一轮触地、或俯仰/横滚超过 0.65 rad (有限倒姿) 时仍正常进
         * Recovery, 因此地面起身和真实倒地不受影响。
         * 显式恢复请求 (例如急停解除后操作手单独发 R) 必须能从 DEAD/
         * RESURRECTION 直接进入 Recovery; 否则急停后姿态满足架空保护时
         * 会永远停在 DEAD, 按恢复键也无效。 */
        if (fsm->recovery_request && target != CHASSIS_MODE_DEAD)
        {
            target = CHASSIS_MODE_RECOVERY;
        }
        else if (target == CHASSIS_MODE_MATURE)
        {
            uint8_t contact = (uint8_t)(detect->on_ground[0] ||
                                        detect->on_ground[1]);
            float tilt = fmaxf(fabsf(ctx->state.theta_b),
                               fabsf(ctx->sensor.roll));
            /* 架空/台架时两腿通常接近竖直; 平躺在底盘上时车体水平但
             * 两腿摆角很大, 不能按"直立架空"一直锁在 DEAD. */
            float leg_tilt = fmaxf(fabsf(ctx->state.theta_l[0]),
                                   fabsf(ctx->state.theta_l[1]));
            float leg_diff = fabsf(ctx->state.theta_l[0] -
                                   ctx->state.theta_l[1]);
            /* 重新使能不再自动起身: 只有显式 recovery_request 才进
             * RECOVERY。姿态接近直立(触地且小倾角/小摆角/左右腿不劈叉)
             * 时直接进 MATURE 恢复平衡; 倒地/劈叉/架空一律留在 DEAD,
             * 等操作手 SD 0->353 显式恢复。
             * (此前倒地会直接回 RECOVERY, 失能后重新使能会把车再次拉起)。 */
            uint8_t upright = (uint8_t)(contact && tilt < 0.60f &&
                                        leg_tilt < 0.60f &&
                                        leg_diff < 0.60f &&
                                        !detect->liftoff);
            target = upright ? CHASSIS_MODE_MATURE : CHASSIS_MODE_DEAD;
        }
#endif
    }
    else if (is_atomic(mode))
    {
        /* 原子动作锁: 只允许自身 Return 或强制打断 (已在上面的分支处理) */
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
        /* 上台阶 Return 后先进入 Recovery 做完整检测/起身交接,
         * Recovery 完成后再由它交给 MATURE。 */
        if (mode == CHASSIS_MODE_STEP && done)
            target = CHASSIS_MODE_MATURE;
        else
            target = done ? CHASSIS_MODE_MATURE : mode;
    }
    else
    {
        /* Lowest 层之前: 动作优先级 Jump > Flight > Step, 最后才是操作手请求 */
        target = CHASSIS_MODE_MATURE;
        /* A finite fallen posture needs ground recovery, even if one wheel
         * simultaneously reports airborne. Hard faults/estop/health have
         * already won arbitration above. */
        /* 倒地不再自动进入 Recovery: 统一进 DEAD 断输出，
         * Recovery 只能由操作手 SD 0->353 手动触发/重发。 */
        uint8_t fall_dead = 0U;
#if CHASSIS_RECOVERY_FALL_SEQ
        fall_dead = (detect->fault == FAULT_FALLEN) ? 1U : 0U;
#endif
#if CHASSIS_STANDUP_IN_RECOVERY
        /* 显式 Recovery 请求优先于倒地 DEAD 判据: 否则倒地时
         * SD 0->353 会被 FAULT_FALLEN 分支吃掉, 永远进不了 Recovery. */
        if (fsm->recovery_request)
            target = CHASSIS_MODE_RECOVERY;
        else
#endif
        if (fall_dead)
            target = CHASSIS_MODE_DEAD;
        else if (fsm->events.need_jump)
            target = CHASSIS_MODE_JUMP;
        else if (fsm->events.need_flight)
            target = CHASSIS_MODE_FLIGHT;
        else if (fsm->events.need_step || manual_step)
            target = CHASSIS_MODE_STEP;
#if CHASSIS_STANDUP_IN_RECOVERY
        else if (fsm->recovery_request)
            target = CHASSIS_MODE_RECOVERY;
#endif
    }

    /* 一次性请求只在一个调度周期内有效 */
    fsm->recovery_request = 0U;
    fsm->step_request = 0U;

    /* ---- 13.5 状态转移 + 退出清理 ---- */
    if (target != mode)
    {
        ctx->last_last_mode = ctx->last_mode;
        ctx->last_mode = mode;
        ctx->mode = target;
        fsm->mode = target;
        fsm->mode_time = 0.0f;
        enter_mode(fsm, ctx, detect, target);
        /* 进入 MATURE 的同一拍也推进平衡步 (交接完成沿不丢 1 ms 输出) */
        if (target == CHASSIS_MODE_MATURE)
            FsmMature_Step(&fsm->mature, ctx, detect, dt);
    }
    else
    {
        fsm->mode_time += dt;
        if (mode == CHASSIS_MODE_MATURE)
            FsmMature_Step(&fsm->mature, ctx, detect, dt);
    }
}
