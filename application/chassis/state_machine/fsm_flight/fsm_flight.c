/**
 * @file fsm_flight.c
 * @brief Flight 子状态机 (文档 13.9)
 */
#include "fsm_flight.h"
#include "model_generated.h"
#include "leg_kinematics.h"
#include "gas_spring.h"
#include <math.h>
#include <string.h>

void FsmFlight_Bind(FsmFlight_t *f, const FsmFlightIo *io)
{
    if (f == 0 || io == 0)
        return;
    f->io = *io;
}

void FsmFlight_Enter(FsmFlight_t *f, ChassisCtx_t *ctx)
{
    if (f == 0)
        return;
    f->phase = FSM_FLIGHT_INIT;
    f->time = 0.0f;
    f->output_valid = 0U;
    f->ds = 0.0f;
    f->speed_cmd = 0.0f;
    f->height_cmd = 0.0f;
    f->land_time = 0.0f;
    if (f->io.leg_ctrl)
    {
        int li;
        memset(f->io.leg_ctrl->support_trim, 0, sizeof(f->io.leg_ctrl->support_trim));
        f->io.leg_ctrl->output_scale = 1.0f;
        for (li = 0; li < CHASSIS_LEG_NUM; ++li)
        {
            PIDReset(&f->io.leg_ctrl->pid[li]);
            f->io.leg_ctrl->vel_integ[li] = 0.0f;
            f->io.leg_ctrl->len_rate_f[li] = 0.0f;
        }
    }
    if (ctx == 0)
        return;

    /* 位置偏差按速度方向单边限幅 (文档 13.9 Init) */
    f->ds = ctx->ref.position_ref - ctx->state.s;
    if (ctx->state.s_dot > 0.0f)
    {
        if (f->ds > 0.8f) f->ds = 0.8f;
        if (f->ds < 0.0f) f->ds = 0.0f;
    }
    else if (ctx->state.s_dot < 0.0f)
    {
        if (f->ds < -0.8f) f->ds = -0.8f;
        if (f->ds > 0.0f) f->ds = 0.0f;
    }
    else
    {
        f->ds = 0.0f;
    }
    f->speed_cmd = ctx->ref.speed_ref;
    f->height_cmd = ctx->ref.leg_len[0]; /* 高度指令用当前腿长近似 */
    /* 空中位置通道被掩码屏蔽, 参考同步到实测避免落地瞬间跳变 */
    ctx->ref.position_ref = ctx->state.s;
    ctx->ref.speed_ref = 0.0f;
    ctx->ref.yaw_rate_ref = 0.0f;
    ctx->ref.gain_mask = FSM_FLIGHT_MASK;
}

int FsmFlight_Step(FsmFlight_t *f, ChassisCtx_t *ctx,
                   const ChassisDetect_t *detect, float dt)
{
    int i;
    float leg_len[CHASSIS_LEG_NUM];
    const ChassisDetect_t *ground_detect = 0;

    if (f == 0 || ctx == 0)
        return 1;
    ground_detect = (detect != 0) ? detect : f->io.detect;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;
    f->time += dt;
    f->output_valid = 0U;

    switch (f->phase)
    {
    case FSM_FLIGHT_INIT:
        f->phase = FSM_FLIGHT_AIR;
        f->time = 0.0f;
        break;

    case FSM_FLIGHT_AIR:
        if (!f->io.armed || f->io.estimator == 0 || f->io.leg_ctrl == 0 ||
            f->io.balance == 0 || f->io.virtual_input == 0)
            return 0;

        ctx->ref.gain_mask = FSM_FLIGHT_MASK;
        /* 空中只控腿摆角: 目标竖直, 俯仰参考取实测 (pitch 通道被掩码屏蔽) */
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            ctx->ref.leg_swing[i] = 0.0f;
            ctx->ref.leg_swing_dot[i] = 0.0f;
            leg_len[i] = f->io.estimator->joints.leg[i].length;
        }
        ctx->ref.pitch = ctx->state.theta_b;
        ctx->ref.pitch_dot = 0.0f;

        /* 空中不跑地面 LQR 的稳态积分/LESO，切回稳态时重新初始化。 */
        BalanceControl_SetIntegralEnabled(f->io.balance, 0U);
        BalanceControl_SetLesoEnabled(f->io.balance, 0U);
        if (BalanceControl_Update(f->io.balance, &ctx->state, &ctx->ref,
                                  leg_len, f->io.virtual_input) != 0)
            return 0;

        /* 腿长: 触地腿沿用常规环, 悬空腿净下推 80 N 主动伸腿。
         * 注意 leg_ctrl->force 是执行器虚拟力 (不含物理气弹簧), 因此
         * 要得到净推力 80 N，需要减去当前气弹簧等效力；并每拍刷新气弹簧
         * 力/力矩，避免腿伸过程中沿用短腿位置的旧弹簧力。
         * 双腿悬空时按左右腿长差做同步修正，避免 CAD 装配/摩擦不对称
         * 造成单侧先伸到底、落地偏滚。 */
        f->io.leg_ctrl->gravity_scale = 1.0f;
        f->io.leg_ctrl->extend_assist = 0.0f;
        f->io.leg_ctrl->breakaway = 0.0f;
        f->io.leg_ctrl->vel_ref = 0.0f;
        f->io.leg_ctrl->damp = 120.0f;
        {
            uint8_t both_air = (ground_detect != 0 &&
                                !ground_detect->on_ground[0] &&
                                !ground_detect->on_ground[1]) ? 1U : 0U;
            float l_other[CHASSIS_LEG_NUM];
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                l_other[i] = f->io.estimator->joints.leg[i ^ 1].length;
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                uint8_t ground = (ground_detect != 0) ? ground_detect->on_ground[i] : 1U;
                if (!ground)
                {
                    float l = f->io.estimator->joints.leg[i].length;
                    float net_push = 0.0f;
                    if (isfinite(l) &&
                        l < LEG_KIN_LEN_MAX - FSM_FLIGHT_PUSH_STOP_MARGIN_M)
                    {
                        net_push = FSM_FLIGHT_PUSH_N;
                        if (both_air && isfinite(l_other[i]) &&
                            isfinite(l))
                        {
                            net_push += FSM_FLIGHT_SYNC_GAIN_N_PER_M *
                                        (l_other[i] - l);
                            if (net_push < 0.0f) net_push = 0.0f;
                            if (net_push > FSM_FLIGHT_PUSH_MAX_N)
                                net_push = FSM_FLIGHT_PUSH_MAX_N;
                        }
                    }
                    LegLengthCtrl_UpdateGas(f->io.leg_ctrl, i,
                                            &f->io.estimator->joints.leg[i],
                                            ctx->state.theta_b);
                    f->io.leg_ctrl->force[i] =
                        f->io.leg_ctrl->gas_force[i] != 0.0f
                            ? net_push - f->io.leg_ctrl->gas_force[i]
                            : net_push;
                    f->io.virtual_input->wheel_torque[i] = 0.0f; /* 悬空轮不出力 */
                }
                else if ((f->io.tick % 2U) == 0U)
                {
                    LegLengthCtrl_Update(f->io.leg_ctrl, i,
                                         &f->io.estimator->joints.leg[i],
                                         ctx->ref.leg_len[i], 0.002f);
                }
            }
        }
        f->output_valid = 1U;

        /* 双腿触地需连续确认约 20 ms 再 Return, 避免落地瞬间轮子弹跳
         * 造成 Flight/Mature 反复切换。 */
        if (ground_detect != 0 && ground_detect->on_ground[0] &&
            ground_detect->on_ground[1])
        {
            f->land_time += dt;
            if (f->land_time >= FSM_FLIGHT_LAND_CONFIRM_S)
            {
                f->phase = FSM_FLIGHT_RETURN;
                f->time = 0.0f;
                f->land_time = 0.0f;
            }
        }
        else
        {
            f->land_time = 0.0f;
        }
        break;

    case FSM_FLIGHT_RETURN:
        /* 交接: 参考同步实测, 位置参考带 Δs 交回 Mature */
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            ctx->ref.leg_swing[i] = ctx->state.theta_l[i];
            ctx->ref.leg_swing_dot[i] = 0.0f;
        }
        ctx->ref.pitch = ctx->state.theta_b;
        ctx->ref.pitch_dot = ctx->state.theta_b_dot;
        ctx->ref.position_ref = ctx->state.s + f->ds;
        ctx->ref.speed_ref = f->speed_cmd;
        ctx->ref.gain_mask = 0x3FFU;
        return 1;

    default:
        break;
    }
    return 0;
}
