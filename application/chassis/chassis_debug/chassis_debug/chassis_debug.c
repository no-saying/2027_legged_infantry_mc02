/**
 * @file chassis_debug.c
 * @brief 台架调试接口与连续录波实现 (从 chassis.c 拆出)
 *
 * chassis.c 不再直接处理这些调试模式, 只填上下文并调用:
 *   ChassisDebug_Init / Poll / Apply / ChassisDebugLog_Tick.
 */
#include "chassis_debug.h"

#include <math.h>
#include <string.h>

#include "SEGGER_RTT.h"
#include "controller.h"
#include "leg_geometry.h"
#include "leg_kinematics.h"
#include "output_map.h"
#include "model_generated.h"
#include "wheel_odometry.h"

/* ---- 命令实例 (Ozone/USB 直接改这些变量) ---- */
ChassisBenchCmd_t chassis_bench;
volatile float chassis_gravity_ff_scale = 0.0f;
ChassisHoldCmd_t chassis_hold[4];
ChassisLegTestCmd_t chassis_legtest;
ChassisWheelSpeedTest_t chassis_wheelspeed;
ChassisLqrTestCmd_t chassis_lqrtest;
ChassisHipTestCmd_t chassis_hiptest;

/* 关闭台架调试时只保留上面的命令结构体 (USB 命令解析仍会写这些变量,
 * 但没有 Poll/Apply 消费), 其余实现与 AXI SRAM 录波缓冲不参与编译。 */
#if CHASSIS_DEBUG_ENABLE

/* ---- 各模式触发序号/起始时刻 (改变 seq 触发一次) ---- */
static uint32_t bench_last_seq;
static uint32_t bench_t0;
/* 气弹簧安全: 台架力矩指令超时后按 1 s 斜坡卸力.
 * 直接清零会让气弹簧瞬间把腿弹开; 急停仍然立即清零. */
#define BENCH_RELEASE_MS 1000U
/* 台架 H 腿长测试的摆角闭环: 参考车腿长/摆角两个环始终同时工作,
 * 只做阻尼压不住气弹簧的 M_theta, 必须把摆角保持住. */
#define LEGTEST_SWING_KP 20.0f   /* N·m/rad */
#define LEGTEST_SWING_KD 1.0f    /* N·m·s/rad */
#define LEGTEST_SWING_M_MAX 12.0f
static uint8_t bench_was_active;
static uint8_t bench_release_active;
static uint32_t bench_release_t0;
static float bench_last_leg[4];
static float bench_last_wheel[CHASSIS_WHEEL_NUM];
static uint32_t legtest_last_seq;
static uint32_t legtest_t0;
static float legtest_sw_ref[CHASSIS_LEG_NUM];
static uint32_t wheelspeed_last_seq;
static uint32_t wheelspeed_t0;
static uint32_t lqrtest_last_seq;
static uint32_t lqrtest_t0;
static uint32_t hiptest_last_seq;
static uint32_t hiptest_t0;

/* ---- 髋关节摆角闭环 ---- */
static PIDInstance hiptest_pid[CHASSIS_LEG_NUM];
static float hiptest_len_ref[CHASSIS_LEG_NUM] = {0.330f, 0.330f};
static float hiptest_m_theta[CHASSIS_LEG_NUM];
static uint8_t hiptest_pid_ready;

void ChassisDebug_Init(void)
{
    int i;
    if (hiptest_pid_ready)
        return;
    {
        PID_Init_Config_s hip_cfg = {
            .Kp = 20.0f,
            .Ki = 8.0f,
            .Kd = 0.3f,
            .MaxOut = 15.0f,
            .MaxOut_ = -15.0f,
            .IntegralLimit = 8.0f,
            /* 死区内 PID 库会把输出清零, 摆角环必须死区 0, 否则到位后腿会
             * 掉出死区再被拉回, 形成 0.1° 左右的抖动 */
            .DeadBand = 0.0f,
            .Improve = PID_Integral_Limit,
        };
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
            PIDInit(&hiptest_pid[i], &hip_cfg);
    }
    hiptest_pid_ready = 1U;
}

uint8_t ChassisDebug_Poll(ChassisDebugCtx *c, float dt)
{
    uint8_t modes = 0U;
    uint32_t now = HAL_GetTick();
    uint32_t tmo;
    int i;
    (void)dt;

    if (c == 0)
        return 0U;
    ChassisDebug_Init();

    /* ---- 台架单电机力矩 (W/J) ---- */
    tmo = chassis_bench.timeout_ms;
    if (chassis_bench.magic == CHASSIS_BENCH_MAGIC &&
        chassis_bench.seq != bench_last_seq)
    {
        bench_last_seq = chassis_bench.seq;
        bench_t0 = now;
    }
    if (tmo == 0U || tmo > 1000U)
        tmo = 200U;
    {
        uint8_t bench_active = (uint8_t)(chassis_bench.magic == CHASSIS_BENCH_MAGIC &&
            bench_last_seq != 0U && c->fsm->estop == 0U &&
            (uint32_t)(now - bench_t0) < tmo);
        if (bench_active)
        {
            bench_was_active = 1U;
            bench_release_active = 0U;
        }
        else if (bench_was_active)
        {
            /* 第一次超时: 锁存最后力矩. 急停直接清零, 其余按斜坡卸力. */
            bench_was_active = 0U;
            for (i = 0; i < 4; ++i)
                bench_last_leg[i] = chassis_bench.leg[i];
            for (i = 0; i < CHASSIS_WHEEL_NUM; ++i)
                bench_last_wheel[i] = chassis_bench.wheel[i];
            if (c->fsm->estop)
            {
                for (i = 0; i < 4; ++i)
                    chassis_bench.leg[i] = 0.0f;
                for (i = 0; i < CHASSIS_WHEEL_NUM; ++i)
                    chassis_bench.wheel[i] = 0.0f;
            }
            else
            {
                bench_release_active = 1U;
                bench_release_t0 = now;
            }
        }
        if (bench_release_active)
        {
            uint32_t elapsed = (uint32_t)(now - bench_release_t0);
            if (elapsed < BENCH_RELEASE_MS)
            {
                float scale = 1.0f - (float)elapsed / (float)BENCH_RELEASE_MS;
                for (i = 0; i < 4; ++i)
                    chassis_bench.leg[i] = bench_last_leg[i] * scale;
                for (i = 0; i < CHASSIS_WHEEL_NUM; ++i)
                    chassis_bench.wheel[i] = bench_last_wheel[i] * scale;
                bench_active = 1U;
            }
            else
            {
                for (i = 0; i < 4; ++i)
                    chassis_bench.leg[i] = 0.0f;
                for (i = 0; i < CHASSIS_WHEEL_NUM; ++i)
                    chassis_bench.wheel[i] = 0.0f;
                bench_release_active = 0U;
            }
        }
        if (bench_active)
            modes |= CHASSIS_DEBUG_MODE_BENCH;
    }

    /* ---- 腿长闭环 (H) ---- */
    tmo = chassis_legtest.timeout_ms;
    if (chassis_legtest.magic == CHASSIS_LEGTEST_MAGIC &&
        chassis_legtest.seq != legtest_last_seq)
    {
        legtest_last_seq = chassis_legtest.seq;
        legtest_t0 = now;
        /* 锁存当前摆角作为 H 测试的摆角参考: 腿长扫描时摆角保持不走. */
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            float sw = c->estimator->joints.leg[i].swing;
            legtest_sw_ref[i] = isfinite(sw) ? sw : 0.0f;
        }
    }
    /* timeout_ms==0 表示持续保持腿长, 直到急停或再次发 H */
    if (tmo > 60000U)
        tmo = 1000U;
    if (chassis_legtest.magic == CHASSIS_LEGTEST_MAGIC &&
        legtest_last_seq != 0U && c->fsm->estop == 0U &&
        (tmo == 0U || (uint32_t)(now - legtest_t0) < tmo))
        modes |= CHASSIS_DEBUG_MODE_LEGTEST;

    /* ---- 髋关节摆角闭环 (T) ---- */
    tmo = chassis_hiptest.timeout_ms;
    if (chassis_hiptest.magic == CHASSIS_HIPTEST_MAGIC &&
        chassis_hiptest.seq != hiptest_last_seq)
    {
        hiptest_last_seq = chassis_hiptest.seq;
        hiptest_t0 = now;
        /* 触发瞬间锁存实测腿长, 摆角环只转不改腿长 */
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            float l = c->estimator->joints.leg[i].length;
            if (!isfinite(l) || l < 0.20f || l > 0.34f)
                l = 0.330f;
            if (l < LEG_KIN_LEN_MIN) l = LEG_KIN_LEN_MIN;
            if (l > LEG_KIN_LEN_MAX) l = LEG_KIN_LEN_MAX;
            hiptest_len_ref[i] = l;
            hiptest_m_theta[i] = 0.0f;
            PIDReset(&hiptest_pid[i]);
        }
    }
    if (tmo == 0U || tmo > 10000U)
        tmo = 2000U;
    if (chassis_hiptest.magic == CHASSIS_HIPTEST_MAGIC &&
        hiptest_last_seq != 0U && c->fsm->estop == 0U &&
        c->raw->leg_online[0] && c->raw->leg_online[1] &&
        c->raw->leg_online[2] && c->raw->leg_online[3] &&
        (uint32_t)(now - hiptest_t0) < tmo)
        modes |= CHASSIS_DEBUG_MODE_HIPTEST;

    /* ---- 轮子速度环 (S) ---- */
    tmo = chassis_wheelspeed.timeout_ms;
    if (chassis_wheelspeed.magic == CHASSIS_WHEELSPEED_MAGIC &&
        chassis_wheelspeed.seq != wheelspeed_last_seq)
    {
        wheelspeed_last_seq = chassis_wheelspeed.seq;
        wheelspeed_t0 = now;
    }
    if (tmo == 0U || tmo > 10000U)
        tmo = 2000U;
    if (chassis_wheelspeed.magic == CHASSIS_WHEELSPEED_MAGIC &&
        wheelspeed_last_seq != 0U && c->fsm->estop == 0U &&
        (uint32_t)(now - wheelspeed_t0) < tmo)
        modes |= CHASSIS_DEBUG_MODE_WHEELSPEED;

    /* ---- LQR 方向测试 (L) ---- */
    tmo = chassis_lqrtest.timeout_ms;
    if (chassis_lqrtest.magic == CHASSIS_LQRTEST_MAGIC &&
        chassis_lqrtest.seq != lqrtest_last_seq)
    {
        lqrtest_last_seq = chassis_lqrtest.seq;
        lqrtest_t0 = now;
    }
    if (tmo == 0U || tmo > 5000U)
        tmo = 2000U;
    if (chassis_lqrtest.magic == CHASSIS_LQRTEST_MAGIC &&
        lqrtest_last_seq != 0U && c->fsm->estop == 0U &&
        (uint32_t)(now - lqrtest_t0) < tmo)
        modes |= CHASSIS_DEBUG_MODE_LQRTEST;

    return modes;
}

void ChassisDebug_Apply(ChassisDebugCtx *c, uint8_t modes, uint32_t tick)
{
    int i;
    if (c == 0)
        return;

    /* ---- 台架单电机力矩 (W/J) ---- */
    if (modes & CHASSIS_DEBUG_MODE_BENCH)
    {
        for (i = 0; i < 2; i++)
        {
            float tq = chassis_bench.wheel[i];
            if (c->wheel_motors[i] != NULL && isfinite(tq) && tq != 0.0f)
            {
                if (tq > 2.0f) tq = 2.0f;
                if (tq < -2.0f) tq = -2.0f;
                DJIMotorSetTorque(c->wheel_motors[i], tq);
            }
        }
        for (i = 0; i < 4; i++)
        {
            float tq = chassis_bench.leg[i];
            DMMotorInstance *m = c->leg_motors[i];
            if (m != NULL && isfinite(tq) && tq != 0.0f)
            {
                if (tq > 30.0f) tq = 30.0f;
                if (tq < -30.0f) tq = -30.0f;
                m->motor_settings.outer_loop_type = OPEN_LOOP;
                m->motor_settings.close_loop_type = OPEN_LOOP;
                DMMotorSetRef(m, tq);
                DMMotorEnable(m);
            }
        }
    }

    /* ---- 腿长闭环 (H) ----
     * LegLengthCtrl -> F_l -> OutputMap(J^T/A^T) -> DM 力矩, 轮子禁用。
     * DM 反馈/控制为 500Hz(2ms), 腿长 PID 必须同频, 否则 D 项在两次相同
     * 测量值之间跳变引起高频振荡。 */
    if ((modes & CHASSIS_DEBUG_MODE_LEGTEST) &&
        !(modes & CHASSIS_DEBUG_MODE_HIPTEST))
    {
        static ChassisVirtualInput_t u;
        {
            /* 前馈按两腿"平均超参考量"统一衰减, 左右用同一个系数 —— 若按
             * 单腿各自衰减, 两腿超量不同会导致左右推力不等, 车体侧偏。 */
            float ff = chassis_gravity_ff_scale;
            float over = 0.0f;
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
                over += c->estimator->joints.leg[i].length - chassis_legtest.leg_len[i];
            over *= 0.5f;
            if (over > 0.0f)
            {
                float sc = 1.0f - over / 0.025f;
                if (sc < 0.0f) sc = 0.0f;
                ff *= sc;
            }
            if (ff < 0.0f) ff = 0.0f;
            c->leg_ctrl->gravity_scale = ff;
        }
        if ((tick % 2U) == 0U)
        {
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
                LegLengthCtrl_Update(c->leg_ctrl, i,
                                     &c->estimator->joints.leg[i],
                                     chassis_legtest.leg_len[i], 0.002f);
        }
        memset(&u, 0, sizeof(u));
        /* 摆角 PD 保持 (参考车腿长/摆角双环): 锁存参考, 不让弹簧 M_θ 把腿甩开 */
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            float sw = c->estimator->joints.leg[i].swing;
            float thd = c->estimator->joints.leg[i].swing_dot;
            float m;
            if (!isfinite(sw)) sw = legtest_sw_ref[i];
            if (!isfinite(thd)) thd = 0.0f;
            m = -(LEGTEST_SWING_KP * (sw - legtest_sw_ref[i])
                  + LEGTEST_SWING_KD * thd);
            if (m > LEGTEST_SWING_M_MAX) m = LEGTEST_SWING_M_MAX;
            if (m < -LEGTEST_SWING_M_MAX) m = -LEGTEST_SWING_M_MAX;
            u.leg_torque[i] = m;
        }
        OutputMap_Apply(&c->estimator->joints, c->leg_ctrl, &u,
                        c->wheel_motors, c->leg_motors, 1U);
    }
    else if (!(modes & CHASSIS_DEBUG_MODE_HIPTEST))
    {
        c->leg_ctrl->gravity_scale = chassis_gravity_ff_scale;
    }

    /* ---- 髋关节摆角闭环 (T) ----
     * 锁存腿长由 LegLengthCtrl 保持, 摆角 PID 输出 M_theta, 两者合成
     * [F_l, M_theta] 经 J^T 下发。竖直=0°, 正=腿向后摆 (PDF 8.1)。 */
    if (modes & CHASSIS_DEBUG_MODE_HIPTEST)
    {
        static ChassisVirtualInput_t u;
        /* 重力前馈必须开: 车体压在腿上时需要 ~80N 支撑力。 */
        c->leg_ctrl->gravity_scale = chassis_gravity_ff_scale;
        memset(&u, 0, sizeof(u));
        if ((tick % 2U) == 0U)
        {
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                float err, l, scale;
                LegLengthCtrl_Update(c->leg_ctrl, i,
                                     &c->estimator->joints.leg[i],
                                     hiptest_len_ref[i], 0.002f);
                err = chassis_hiptest.swing_deg[i] * DEG2RAD -
                      c->estimator->joints.leg[i].swing;
                while (err > 3.14159265f) err -= 6.28318531f;
                while (err < -3.14159265f) err += 6.28318531f;

                /* 腿长拟合范围(167~330)交给腿长环拉回; 只有超出机械安全范围
                 * (150/350mm)才关摆角力矩, 防止机构硬限位后雅可比奇异振荡 */
                l = c->estimator->joints.leg[i].length;
                scale = (l > 0.150f && l < 0.350f) ? 1.0f : 0.0f;

                {
                    float swing = c->estimator->joints.leg[i].swing;
                    float m_leg = (i == LEG_SIDE_LEFT) ? MODEL_M_LEG_L
                                                       : MODEL_M_LEG_R;
                    float m_theta =
                        PIDCalculateWithDt(&hiptest_pid[i], 0.0f, err, 0.002f);

                    /* 腿悬空时的自重重力补偿 */
                    m_theta += (m_leg * LegGeometry_Lb(l) + MODEL_M_WHEEL * l) *
                               9.81f * sinf(swing);

                    if (err > 0.01f)
                        m_theta += 1.5f;
                    else if (err < -0.01f)
                        m_theta -= 1.5f;
                    if (m_theta > 6.0f) m_theta = 6.0f;
                    if (m_theta < -6.0f) m_theta = -6.0f;
                    hiptest_m_theta[i] = m_theta * scale;
                }
            }
        }
        /* 500Hz 计算, 1kHz 下发: 奇数拍保持上一拍力矩, 避免通断抖动 */
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
            u.leg_torque[i] = hiptest_m_theta[i];
        OutputMap_Apply(&c->estimator->joints, c->leg_ctrl, &u,
                        c->wheel_motors, c->leg_motors, 1U);
    }

    /* ---- LQR 方向测试 (L): 只计算不下发, 结果看 balance.u / 录波 29~32 ---- */
    if (modes & CHASSIS_DEBUG_MODE_LQRTEST)
    {
        static ChassisVirtualInput_t u;
        static float leg_len[CHASSIS_LEG_NUM];
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
            leg_len[i] = c->estimator->joints.leg[i].length;

        c->ctx->ref.pitch = chassis_lqrtest.pitch_ref_deg * DEG2RAD;
        c->ctx->ref.pitch_dot = 0.0f;
        c->ctx->ref.leg_swing[0] = chassis_lqrtest.swing_ref_deg * DEG2RAD;
        c->ctx->ref.leg_swing[1] = chassis_lqrtest.swing_ref_deg * DEG2RAD;
        c->ctx->ref.leg_swing_dot[0] = 0.0f;
        c->ctx->ref.leg_swing_dot[1] = 0.0f;
        c->ctx->ref.speed_ref = 0.0f;
        c->ctx->ref.position_ref = c->ctx->state.s;
        c->ctx->ref.gain_mask = 0x3FFU;
        BalanceControl_SetIntegralEnabled(c->balance, 0U);
        BalanceControl_SetLesoEnabled(c->balance, 0U);
        (void)BalanceControl_Update(c->balance, &c->ctx->state,
                                    &c->ctx->ref, leg_len, &u);
    }

    /* ---- 轮子速度环 (S): 走 DJI 内部 speed_PID (100Hz 抽帧) ---- */
    if (modes & CHASSIS_DEBUG_MODE_WHEELSPEED)
    {
        for (i = 0; i < 2; i++)
        {
            if (c->wheel_motors[i] != NULL)
            {
                float spd = chassis_wheelspeed.speed[i];
                if (spd > 45.0f) spd = 45.0f;
                if (spd < -45.0f) spd = -45.0f;
                DJIMotorSetRef(c->wheel_motors[i], spd);
                DJIMotorEnable(c->wheel_motors[i]);
            }
        }
    }
}

/* ---- 台架驻车保持 (未 arm 待命; 只在 CHASSIS_DEBUG_ENABLE 下编译) ----
 * 串联腿零力矩会被自重慢慢撑开 (148mm/-5° -> 366mm/-35° 翻过死点),
 * 以进入时的实测腿长/摆角为目标做轻力保持, 力限 ±30N。 */
typedef struct
{
    uint8_t init;
    float len[CHASSIS_LEG_NUM];
    float swing[CHASSIS_LEG_NUM];
    float swing_rate_f[CHASSIS_LEG_NUM]; /* 40ms 低通, 压 DM 速率反馈高频极限环 */
    uint16_t push_cnt; /* 人手推腿让位计数 (0.2s 重新锁存) */
} ChassisParkHold;
static ChassisParkHold park;

uint8_t ChassisDebugParkHold(ChassisDebugCtx *c, uint32_t tick, uint8_t active)
{
    /* 驻车保持: MATURE 且未 arm。串联腿零力矩时会被自重慢慢撑开
     * (实测待机几十秒左腿 148mm/-5° -> 366mm/-35°, 翻过死点后
     * FAULT_DEAD 锁死, 再 arm 也起不来)。以进入时的实测腿长/摆角
     * 为目标轻力保持: 腿不会塌, 目标就是当前位姿, 也不会"上电自己动"。
     * 力限 ±30N (两腿共 60N < 车重, 不会把车顶离台架)。 */
    int i;
    if (c == 0 || c->estimator == 0 || c->leg_ctrl == 0)
        return 0U;
    if (!active)
    {
        park.init = 0U;
        return 0U;
    }
    if (!park.init)
    {
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            park.len[i] = c->estimator->joints.leg[i].length;
            park.swing[i] = c->estimator->joints.leg[i].swing;
            park.swing_rate_f[i] = 0.0f;
        }
        park.push_cnt = 0U;
        park.init = 1U;
    }
    else
    {
        /* 手动摆腿让位: 腿长偏差 >10mm 或摆角偏差 >2° 持续 0.2s
         * (200 拍 @1kHz) 就认为操作手在推腿, 把目标重新锁存到当前
         * 位姿。自重慢漂只有 ~5mm/s / ~1°/s, 0.2s 内远达不到阈值,
         * 不会误触发; 人手推很容易超过。 */
        uint8_t pushed = 0U;
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            float de = fabsf(c->estimator->joints.leg[i].length
                             - park.len[i]);
            float da = fabsf(c->estimator->joints.leg[i].swing
                             - park.swing[i]);
            if (de > 0.010f || da > 0.0349f)
                pushed = 1U;
        }
        if (pushed)
        {
            if (park.push_cnt < 200U)
                park.push_cnt++;
        }
        else if (park.push_cnt > 0U)
        {
            park.push_cnt--;
        }
        if (park.push_cnt >= 200U)
        {
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                park.len[i] = c->estimator->joints.leg[i].length;
                park.swing[i] = c->estimator->joints.leg[i].swing;
                /* 误差突然归零, 清掉位置环积分, 避免残余力顶一下 */
                c->leg_ctrl->pid[i].Iout = 0.0f;
            }
            park.push_cnt = 0U;
        }
    }
    c->leg_ctrl->gravity_scale = 0.0f;
    c->leg_ctrl->vel_ref = 0.0f;
    c->leg_ctrl->extend_assist = 0.0f;
    c->leg_ctrl->breakaway = 0.0f;
    c->leg_ctrl->damp = 120.0f;
    if ((tick % 2U) == 0U)
    {
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
            LegLengthCtrl_Update(c->leg_ctrl, i,
                                 &c->estimator->joints.leg[i],
                                 park.len[i], 0.002f);
    }
    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        /* force 已包含 -gas_force 的气弹簧补偿。这里限的是"抵消弹簧后"
         * 的净保持力 ±30N；若直接夹 force 会把 -100~-200N 的补偿削成
         * -30N，气弹簧反而把腿推开，到长腿段弹簧反号形成来回振荡。 */
        float spring = c->leg_ctrl->gas_force[i];
        float hold = c->leg_ctrl->force[i] + spring;
        if (hold > 30.0f) hold = 30.0f;
        if (hold < -30.0f) hold = -30.0f;
        c->leg_ctrl->force[i] = hold - spring;
    }
    {
        static ChassisVirtualInput_t u0;
        const float alpha = 0.001f / (0.040f + 0.001f);
        memset(&u0, 0, sizeof(u0));
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            float th = c->estimator->joints.leg[i].swing;
            float thd = c->estimator->joints.leg[i].swing_dot;
            float m;
            if (!isfinite(th)) th = park.swing[i];
            if (isfinite(thd))
                park.swing_rate_f[i] += (thd - park.swing_rate_f[i]) * alpha;
            m = 120.0f * (park.swing[i] - th)
                - 2.0f * park.swing_rate_f[i];
            if (m > 10.0f) m = 10.0f;
            if (m < -10.0f) m = -10.0f;
            u0.leg_torque[i] = m;
        }
        if ((c->estimator->rotary_active ? OutputMap_ApplyRotary
                                         : OutputMap_Apply)
                (&c->estimator->joints, c->leg_ctrl,
                 &u0, c->wheel_motors, c->leg_motors, 1U) == 0)
            return 1U;
    }
    return 0U;
}

/* =====================================================================
 * 34 通道连续录波 (原 chassis.c 末尾)
 * 通道: 0 θb, 1/2 θL/R, 3/4 lenL/R, 5/6 FL/R, 7 s_dot,
 * 8/9 轮矩命令, 10 s, 11 speed_ref, 12/13 原始轮速, 14 flags,
 * 15/16 LQR 限幅后的虚拟腿摆矩 L/R, 17/18 腿长参考 L/R,
 * 19 pitch_ref, 20 speed_err_limit, 21 θb_dot, 22/23 θL/R_dot,
 * 24/25 swing_ref L/R, 26 position_ref, 27/28 LQR yaw/yaw-rate errors,
 * 29..32 LQR 未限幅输出 wheel L/R, leg L/R, 33 handover alpha。
 * flags: bit0 积分使能, 1/2 触地, 3 交接完成, 4 位置参考有效, 5 LQR 输出,
 *        6 Recovery 正在输出, 8..11 Recovery 阶段, 12..15 冻结原因
 *        (1 估计无效, 2 hard_stop, 3 estop, 4 故障, 5 俯仰>0.5, 6 俯仰角速度>3,
 *         只写在冻结前最后一拍)。
 * ===================================================================== */
/* 单拍采样 (chassis.c 只传本拍标志, 其余从上下文组装) */
typedef struct
{
    float theta_b, theta_L, theta_R, len_L, len_R, F_L, F_R, s_dot;
    float Tw_L, Tw_R, s, speed_ref, wheel_v_L, wheel_v_R, flags;
    float leg_torque_L, leg_torque_R, len_ref_L, len_ref_R, pitch_ref;
    float speed_err_limit, theta_b_dot, theta_L_dot, theta_R_dot;
    float swing_ref_L, swing_ref_R, position_ref, yaw_err, yaw_rate_err;
    float u_wheel_L, u_wheel_R, u_leg_L, u_leg_R, handover_alpha;
} ChassisDebugLogSample;

static void sample_from_context(const ChassisDebugCtx *c,
                                ChassisDebugLogSample *s,
                                uint8_t lqr_active, uint8_t s_ref_valid)
{
    const ChassisState_t *st = &c->ctx->state;
    const ChassisRef_t *ref = &c->ctx->ref;
    s->theta_b = st->theta_b;
    s->theta_L = st->theta_l[0];
    s->theta_R = st->theta_l[1];
    s->len_L = c->estimator->joints.leg[0].length;
    s->len_R = c->estimator->joints.leg[1].length;
    s->F_L = c->leg_ctrl->force[0];
    s->F_R = c->leg_ctrl->force[1];
    s->s_dot = st->s_dot;
    s->Tw_L = c->wheel_motors[0]
        ? c->wheel_motors[0]->torque_ref_nm * WHEEL_DIR_SIGN_LEFT : 0.0f;
    s->Tw_R = c->wheel_motors[1]
        ? c->wheel_motors[1]->torque_ref_nm * WHEEL_DIR_SIGN_RIGHT : 0.0f;
    s->s = st->s;
    s->speed_ref = ref->speed_ref;
    s->wheel_v_L = isfinite(c->raw->wheel_omega[0])
        ? c->raw->wheel_omega[0] * WHEEL_DIR_SIGN_LEFT * MODEL_R_WHEEL : 0.0f;
    s->wheel_v_R = isfinite(c->raw->wheel_omega[1])
        ? c->raw->wheel_omega[1] * WHEEL_DIR_SIGN_RIGHT * MODEL_R_WHEEL : 0.0f;
    s->flags = (float)((c->balance->int_on ? 1U : 0U) |
        ((c->ctx->detect.on_ground[0] ? 1U : 0U) << 1) |
        ((c->ctx->detect.on_ground[1] ? 1U : 0U) << 2) |
        (((c->handover && c->handover->started && c->handover->alpha >= 1.0f)
          ? 1U : 0U) << 3) |
        ((s_ref_valid ? 1U : 0U) << 4) |
        ((lqr_active ? 1U : 0U) << 5) |
        /* bit6: Recovery 正在输出; bit8..11: Recovery 阶段
         * (0 IDLE,1 ALIGN,2 RAISE,3 HOLD,4 DONE, ...)。用来判断
         * "没进 LQR" 到底卡在摆正还是抬升。 */
        ((c->fsm && c->fsm->recovery.active ? 1U : 0U) << 6) |
        ((uint32_t)((c->fsm ? c->fsm->recovery.phase : 0U) & 0x0FU) << 8));
    s->leg_torque_L = lqr_active ? c->virtual_input->leg_torque[0] : 0.0f;
    s->leg_torque_R = lqr_active ? c->virtual_input->leg_torque[1] : 0.0f;
    s->len_ref_L = ref->leg_len[0];
    s->len_ref_R = ref->leg_len[1];
    s->pitch_ref = ref->pitch;
    s->speed_err_limit = c->balance->speed_err_limit;
    s->theta_b_dot = st->theta_b_dot;
    s->theta_L_dot = st->theta_l_dot[0];
    s->theta_R_dot = st->theta_l_dot[1];
    s->swing_ref_L = ref->leg_swing[0];
    s->swing_ref_R = ref->leg_swing[1];
    s->position_ref = ref->position_ref;
    s->yaw_err = lqr_active ? c->balance->x_err[2] : 0.0f;
    s->yaw_rate_err = lqr_active ? c->balance->x_err[3] : 0.0f;
    s->u_wheel_L = lqr_active ? c->balance->u[0] : 0.0f;
    s->u_wheel_R = lqr_active ? c->balance->u[1] : 0.0f;
    s->u_leg_L = lqr_active ? c->balance->u[2] : 0.0f;
    s->u_leg_R = lqr_active ? c->balance->u[3] : 0.0f;
    s->handover_alpha = (c->handover && c->handover->started)
        ? c->handover->alpha : 0.0f;
}

/* ---- RAM 连续遥测录波 (AXI SRAM2 .diag_log) ---- */
ChassisRamLogMeta chassis_ram_log_meta = {
    CHASSIS_RAM_LOG_MAGIC, 1U, CHASSIS_RAM_LOG_SAMPLES,
    CHASSIS_RAM_LOG_DIV, 0U};
__attribute__((section(".diag_log"), aligned(32), used))
volatile ChassisRamLogFrame chassis_ram_log[CHASSIS_RAM_LOG_SAMPLES];

static void ram_log_sample(const ChassisDebugCtx *c,
                           uint8_t lqr_active, uint8_t s_ref_valid)
{
    volatile ChassisRamLogFrame *f;
    uint32_t head, flags;
    const ChassisState_t *st;
    const ChassisRef_t *ref;
    if (c == 0 || c->ctx == 0 || c->estimator == 0 || c->raw == 0 ||
        c->balance == 0 || c->virtual_input == 0)
        return;
    head = chassis_ram_log_meta.head;
    f = &chassis_ram_log[head % CHASSIS_RAM_LOG_SAMPLES];
    st = &c->ctx->state;
    ref = &c->ctx->ref;
    f->timestamp_ms = HAL_GetTick();
    f->s = st->s;
    f->s_dot = st->s_dot;
    f->speed_ref = ref->speed_ref;
    f->command_speed = c->ctx->command.speed;
    f->position_ref = ref->position_ref;
    f->odom_left = c->estimator->odom.left;
    f->odom_right = c->estimator->odom.right;
    f->raw_wheel_l = isfinite(c->raw->wheel_omega[0])
        ? c->raw->wheel_omega[0] * WHEEL_DIR_SIGN_LEFT * MODEL_R_WHEEL : 0.0f;
    f->raw_wheel_r = isfinite(c->raw->wheel_omega[1])
        ? c->raw->wheel_omega[1] * WHEEL_DIR_SIGN_RIGHT * MODEL_R_WHEEL : 0.0f;
    f->wheel_torque_l = c->virtual_input->wheel_torque[0];
    f->wheel_torque_r = c->virtual_input->wheel_torque[1];
    f->balance_u_wl = c->balance->u[0];
    f->balance_u_wr = c->balance->u[1];
    f->pitch = st->theta_b;
    f->pitch_ref = ref->pitch;
    f->pitch_dot = st->theta_b_dot;
    f->leg_swing_l = st->theta_l[0];
    f->leg_swing_r = st->theta_l[1];
    f->swing_ref_l = ref->leg_swing[0];
    f->swing_ref_r = ref->leg_swing[1];
    f->leg_len_l = c->estimator->joints.leg[0].length;
    f->leg_len_r = c->estimator->joints.leg[1].length;
    f->handover_alpha = (c->handover != 0 && c->handover->started)
        ? c->handover->alpha : 0.0f;
    f->speed_err_limit = c->balance->speed_err_limit;
    f->i_sd = c->balance->i_sd;
    f->i_thb = c->balance->i_thb;
    f->track_scale = c->balance->track_scale;
    f->com_pitch_trim = c->estimator->com.pitch_trim;
    f->com_x = c->estimator->com.x_com;
    flags = (uint32_t)(c->ctx->mode & 0x07U)
        | ((uint32_t)(c->fsm ? (c->fsm->recovery.phase & 0x0FU) : 0U) << 4)
        | ((uint32_t)(c->detect ? (c->detect->fault & 0x07U) : 0U) << 12)
        | ((c->handover != 0 && c->handover->started ? 1U : 0U) << 16)
        | ((c->handover != 0 && c->handover->offset_valid ? 1U : 0U) << 17)
        | ((c->balance->int_on ? 1U : 0U) << 18)
        | ((lqr_active ? 1U : 0U) << 19)
        | ((s_ref_valid ? 1U : 0U) << 20)
        | ((c->estimator->valid ? 1U : 0U) << 21)
        | ((c->ctx->work_mode & 0x03U) << 22);
    f->flags = flags;
    f->reserved = 0U;
    chassis_ram_log_meta.head = head + 1U;
}

/* ---- RTT 实时遥测 (替代 34 通道 RAM 录波) ----
 * 100 Hz 一行 CSV (用 JLinkRTTLogger 直接抓, 不再 dump 内存):
 * T,n,mode,fault,phase,thb_mrad,thL_mrad,thR_mrad,lenL_mm,lenR_mm,
 *   refL_mm,refR_mm,FL_0.1N,FR_0.1N,TwL_mNm,TwR_mNm,wvL_cmps,wvR_cmps,
 *   sdot_cmps,alpha_1e-3,flags
 * 事件行 (原因变化时): E,n,reason,mode,phase
 * reason: 1 估计无效, 2 hard_stop, 3 estop, 4 故障(DANGEROUS 及以上),
 *         5 |θb|>0.5, 6 |θb_dot|>3 */
static volatile uint32_t dbg_log_n;
static uint8_t dbg_log_last_reason;

void ChassisDebugLog_OnArm(void)
{
    dbg_log_n = 0U;
    dbg_log_last_reason = 0xFFU;
    chassis_ram_log_meta.magic = CHASSIS_RAM_LOG_MAGIC;
    chassis_ram_log_meta.version = 1U;
    chassis_ram_log_meta.samples = CHASSIS_RAM_LOG_SAMPLES;
    chassis_ram_log_meta.div = CHASSIS_RAM_LOG_DIV;
    chassis_ram_log_meta.head = 0U;
    SEGGER_RTT_printf(0, "# RTT telemetry armed, T=100Hz\r\n");
}

void ChassisDebugLog_Tick(const ChassisDebugCtx *c, uint8_t lqr_active,
                          uint8_t s_ref_valid, uint8_t armed, uint8_t hard_stop)
{
    ChassisDebugLogSample sample;
    uint32_t n, flags;
    uint8_t reason = 0U;

    if (c == 0 || !armed)
    {
        dbg_log_last_reason = 0xFFU;
        return;
    }
    n = dbg_log_n++;

    if (!c->estimator->valid)
        reason = 1U;
    else if (hard_stop)
        reason = 2U;
    else if (c->fsm != 0 && c->fsm->estop)
        reason = 3U;
    else if (c->detect->fault >= FAULT_DANGEROUS)
        reason = 4U;
    else if (isfinite(c->ctx->state.theta_b) &&
             fabsf(c->ctx->state.theta_b) > 0.50f)
        reason = 5U;
    else if (isfinite(c->ctx->state.theta_b_dot) &&
             fabsf(c->ctx->state.theta_b_dot) > 3.0f)
        reason = 6U;

    if (reason != dbg_log_last_reason)
    {
        SEGGER_RTT_printf(0, "E,%u,%u,%u,%u\r\n", (unsigned)n, (unsigned)reason,
                          (unsigned)c->ctx->mode,
                          (unsigned)(c->fsm ? c->fsm->recovery.phase : 0U));
        dbg_log_last_reason = reason;
    }

    if ((n % 10U) != 0U)
        return; /* 100 Hz */

    sample_from_context(c, &sample, lqr_active, s_ref_valid);
    ram_log_sample(c, lqr_active, s_ref_valid);
    flags = (uint32_t)sample.flags;
    SEGGER_RTT_printf(0,
        "T,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%d,%d,%d,%d\r\n",
        (unsigned)n,
        (unsigned)c->ctx->mode,
        (unsigned)c->detect->fault,
        (unsigned)(c->fsm ? c->fsm->recovery.phase : 0U),
        (int)lroundf(sample.theta_b * 1000.0f),
        (int)lroundf(sample.theta_L * 1000.0f),
        (int)lroundf(sample.theta_R * 1000.0f),
        (int)lroundf(sample.len_L * 1000.0f),
        (int)lroundf(sample.len_R * 1000.0f),
        (int)lroundf(sample.len_ref_L * 1000.0f),
        (int)lroundf(sample.len_ref_R * 1000.0f),
        (int)lroundf(sample.F_L * 10.0f),
        (int)lroundf(sample.F_R * 10.0f),
        (int)lroundf(sample.Tw_L * 1000.0f),
        (int)lroundf(sample.Tw_R * 1000.0f),
        (int)lroundf(sample.wheel_v_L * 100.0f),
        (int)lroundf(sample.wheel_v_R * 100.0f),
        (int)lroundf(sample.s_dot * 100.0f),
        (int)lroundf(sample.handover_alpha * 1000.0f),
        (unsigned)flags,
        /* 摆正/起身实际下发的虚拟腿摆矩 (mN·m) 和摆角速度 (mrad/s):
         * 用来判断摆角是"被指令推着走"(同号)还是外力/假姿态。 */
        (int)lroundf(c->ctx->input.leg_torque[0] * 1000.0f),
        (int)lroundf(c->ctx->input.leg_torque[1] * 1000.0f),
        (int)lroundf(sample.theta_L_dot * 1000.0f),
        (int)lroundf(sample.theta_R_dot * 1000.0f));
}

#endif /* CHASSIS_DEBUG_ENABLE */
