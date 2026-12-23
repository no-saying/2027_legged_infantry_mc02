/**
 * @file wheel_ident.c
 * @brief 轮毂辨识激励序列 + RTT 流式采集 (见 wheel_ident.h)
 *
 * RTT CSV 每 10 拍 (100 Hz) 一行:
 *   WI,tick,mode,side,v_ref,v_L,v_R,tau_L,tau_R,cur_L,cur_R
 *   v_*   : 输出轴速度 rad/s (测量)
 *   tau_* : 速度环输出保持值 N·m (摩擦辨识的核心观测量)
 *   cur_* : 电机电流 A (measure.real_current)
 * mode: 0 IDLE, 1 STRIBECK, 2 SPEED_STEP
 */
#include "wheel_ident.h"
#include "SEGGER_RTT.h"
#include <math.h>
#include <string.h>

/* 摩擦扫点序列 (输出轴 rad/s): 低速密、高速疏, 正反各一组 */
static const float s_stribeck_sweep[] = {
     0.05f,  0.10f,  0.15f,  0.20f,  0.30f,  0.40f,  0.60f,  0.80f,
     1.00f,  1.50f,  2.00f,  3.00f,  4.00f,
    -0.05f, -0.10f, -0.15f, -0.20f, -0.30f, -0.40f, -0.60f, -0.80f,
    -1.00f, -1.50f, -2.00f, -3.00f, -4.00f
};
#define WI_STRIBECK_POINTS \
    (sizeof(s_stribeck_sweep) / sizeof(s_stribeck_sweep[0]))

#define WI_HOLD_TICKS    500U  /* 每个扫点保持 0.5 s (1kHz) */
#define WI_STEP_PERIOD   2000U /* 阶跃周期 2 s: 1 s 高 1 s 低 */
#define WI_STEP_AMP      1.0f  /* 默认阶跃幅值 rad/s */
#define WI_LOOP_PERIOD_MS 1U   /* 速度环 1kHz */
#define WI_WHEEL_TQ_MAX 2.0f   /* 辨识期间轮矩硬限幅 (N·m), 台架安全限制 2 N·m */

WheelIdent_t g_wheel_ident;

/* RAM 采集缓冲: 100 Hz, 15 s, 7x int16/样本 */
typedef struct
{
    int16_t vref, vL, vR, tauL, tauR, curL, curR;
} WiSample;
static WiSample wi_buf[WI_BUF_N];
volatile uint32_t wi_buf_n;
static uint8_t wi_slow_div; /* 100 Hz 分频 */

static float wheel_speed_rads(const DJIMotorInstance *m)
{
    float ratio;
    if (m == 0)
        return 0.0f;
    ratio = DJIMotorOutputReductionRatio(m);
    if (ratio < 1.0e-3f)
        ratio = 1.0f;
    return m->measure.speed_aps * 0.017453292519943295f / ratio;
}

static void wi_set_speed(WheelIdent_t *wi, float v)
{
    int s;
    for (s = 0; s < 2; ++s)
    {
        DJIMotorInstance *m = wi->wheel[s];
        if (m == 0)
            continue;
        if (wi->side == 2U || s == wi->side)
        {
            DJIMotorSetRef(m, v);
            DJIMotorEnable(m);
        }
        else
        {
            DJIMotorSetRef(m, 0.0f);
            DJIMotorEnable(m);
        }
    }
}

/* 辨识期间把速度环输出限幅钳到 ±WI_WHEEL_TQ_MAX (2 N·m), 退出恢复原值。
 * 换减速箱后速度环 MaxOut 配的是 6 N·m; 台架辨识明确限制 2 N·m,
 * 防止轮子堵转/阻力测试超过安全力矩。 */
static void wi_set_speed_pid_limit(WheelIdent_t *wi, int limit)
{
    int s;
    for (s = 0; s < 2; ++s)
    {
        DJIMotorInstance *m = wi->wheel[s];
        PIDInstance *p;
        if (m == 0)
            continue;
        p = &m->motor_controller.speed_PID;
        if (limit)
        {
            wi->sp_max_out[s] = p->MaxOut;
            wi->sp_max_out_neg[s] = p->MaxOut_;
            wi->sp_i_limit[s] = p->IntegralLimit;
            p->MaxOut = WI_WHEEL_TQ_MAX;
            p->MaxOut_ = -WI_WHEEL_TQ_MAX;
            if (p->IntegralLimit > WI_WHEEL_TQ_MAX)
                p->IntegralLimit = WI_WHEEL_TQ_MAX;
            if (p->Iout > WI_WHEEL_TQ_MAX)
                p->Iout = WI_WHEEL_TQ_MAX;
            if (p->Iout < -WI_WHEEL_TQ_MAX)
                p->Iout = -WI_WHEEL_TQ_MAX;
        }
        else
        {
            p->MaxOut = wi->sp_max_out[s];
            p->MaxOut_ = wi->sp_max_out_neg[s];
            p->IntegralLimit = wi->sp_i_limit[s];
        }
    }
}

void WheelIdent_Init(WheelIdent_t *wi, DJIMotorInstance *wheel0,
                     DJIMotorInstance *wheel1)
{
    if (wi == 0)
        return;
    memset(wi, 0, sizeof(*wi));
    wi->wheel[0] = wheel0;
    wi->wheel[1] = wheel1;
}

void WheelIdent_StartStribeck(WheelIdent_t *wi, uint8_t side)
{
    int s;
    if (wi == 0)
        return;
    wi->mode = WHEEL_IDENT_STRIBECK;
    wi->side = side > 2U ? 2U : side;
    wi->point_idx = 0U;
    wi->hold_tick = 0U;
    wi->step_phase = 0U;
    wi->v_ref = s_stribeck_sweep[0];
    for (s = 0; s < 2; ++s)
    {
        if (wi->wheel[s] != 0)
        {
            wi->ff_enable_saved[s] = wi->wheel[s]->friction_ff_enable;
            wi->wheel[s]->friction_ff_enable = 0U; /* 关前馈, 纯 PID 输出=摩擦 */
        }
    }
    wi->running = 1U;
    wi_buf_n = 0U;
    wi_slow_div = 0U;
    wi_set_speed_pid_limit(wi, 1);
    wi_set_speed(wi, wi->v_ref);
    SEGGER_RTT_printf(0, "# WHEEL_IDENT STRIBECK side=%u points=%u\r\n",
                      (unsigned)wi->side, (unsigned)WI_STRIBECK_POINTS);
}

void WheelIdent_StartSpeedStep(WheelIdent_t *wi, uint8_t side, float amplitude)
{
    int s;
    if (wi == 0)
        return;
    if (!isfinite(amplitude) || amplitude <= 0.0f || amplitude > 8.0f)
        amplitude = WI_STEP_AMP;
    wi->mode = WHEEL_IDENT_SPEED_STEP;
    wi->side = side > 2U ? 2U : side;
    wi->point_idx = 0U;
    wi->hold_tick = 0U;
    wi->step_phase = 0U;
    wi->v_ref = amplitude;
    for (s = 0; s < 2; ++s)
    {
        if (wi->wheel[s] != 0)
        {
            wi->ff_enable_saved[s] = wi->wheel[s]->friction_ff_enable;
            wi->wheel[s]->friction_ff_enable = 0U;
        }
    }
    wi->running = 1U;
    wi_buf_n = 0U;
    wi_slow_div = 0U;
    wi_set_speed_pid_limit(wi, 1);
    wi_set_speed(wi, wi->v_ref);
    SEGGER_RTT_printf(0, "# WHEEL_IDENT SPEED_STEP side=%u amp=%.3f\r\n",
                      (unsigned)wi->side, (double)amplitude);
}

void WheelIdent_Stop(WheelIdent_t *wi)
{
    int s;
    if (wi == 0)
        return;
    for (s = 0; s < 2; ++s)
    {
        DJIMotorInstance *m = wi->wheel[s];
        if (m != 0)
        {
            m->friction_ff_enable = wi->ff_enable_saved[s];
            DJIMotorSetRef(m, 0.0f);
        }
    }
    wi_set_speed_pid_limit(wi, 0);
    wi->running = 0U;
    wi->mode = WHEEL_IDENT_IDLE;
    SEGGER_RTT_printf(0, "# WHEEL_IDENT stopped\r\n");
}

int WheelIdent_Tick(WheelIdent_t *wi, uint32_t tick)
{
    float v[2], tau[2], cur[2];
    int s;

    if (wi == 0 || !wi->running)
        return 0;

    /* ---- 激励序列推进 ---- */
    if (wi->mode == WHEEL_IDENT_STRIBECK)
    {
        if (wi->hold_tick >= WI_HOLD_TICKS)
        {
            wi->point_idx++;
            if (wi->point_idx >= WI_STRIBECK_POINTS)
            {
                SEGGER_RTT_printf(0, "# WHEEL_IDENT STRIBECK done\r\n");
                WheelIdent_Stop(wi);
                return 0;
            }
            wi->v_ref = s_stribeck_sweep[wi->point_idx];
            wi->hold_tick = 0U;
            wi_set_speed(wi, wi->v_ref);
        }
        wi->hold_tick++;
    }
    else if (wi->mode == WHEEL_IDENT_SPEED_STEP)
    {
        wi->step_phase++;
        if (wi->step_phase >= WI_STEP_PERIOD)
        {
            wi->step_phase = 0U;
            wi->v_ref = -wi->v_ref;
            wi_set_speed(wi, wi->v_ref);
        }
    }

    /* ---- 采样 (仅 active side; 另一侧保持 0 但不采集) ---- */
    for (s = 0; s < 2; ++s)
    {
        DJIMotorInstance *m = wi->wheel[s];
        v[s] = wheel_speed_rads(m);
        tau[s] = (m != 0) ? m->speed_loop_hold : 0.0f;
        /* real_current 是 C620 原始计数 (±16384 <-> ±20A), 换成 A 再存 */
        cur[s] = (m != 0) ? (float)m->measure.real_current *
                                 (20.0f / 16384.0f) : 0.0f;
    }

    /* ---- RAM 缓冲 (100 Hz) ---- */
    if (++wi_slow_div >= 10U)
    {
        wi_slow_div = 0U;
        if (wi_buf_n < WI_BUF_N)
        {
            WiSample *b = &wi_buf[wi_buf_n++];
            b->vref = (int16_t)lroundf(wi->v_ref * 1000.0f);
            b->vL = (int16_t)lroundf(v[0] * 1000.0f);
            b->vR = (int16_t)lroundf(v[1] * 1000.0f);
            b->tauL = (int16_t)lroundf(tau[0] * 10000.0f);
            b->tauR = (int16_t)lroundf(tau[1] * 10000.0f);
            b->curL = (int16_t)lroundf(cur[0] * 100.0f);
            b->curR = (int16_t)lroundf(cur[1] * 100.0f);
        }
    }

    /* ---- RTT 流式输出 (100 Hz) ----
     * SEGGER_RTT_printf 不支持 %f, 全部转定点整数: 速度/力矩 x10000,
     * 电流 x100。解析脚本按同样比例还原。 */
    if ((tick % 10U) == 0U)
    {
        SEGGER_RTT_printf(0,
            "WI,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d\r\n",
            (unsigned)tick, (unsigned)wi->mode, (unsigned)wi->side,
            (int)lroundf(wi->v_ref * 10000.0f),
            (int)lroundf(v[0] * 10000.0f), (int)lroundf(v[1] * 10000.0f),
            (int)lroundf(tau[0] * 10000.0f), (int)lroundf(tau[1] * 10000.0f),
            (int)lroundf(cur[0] * 100.0f), (int)lroundf(cur[1] * 100.0f));
    }

    return 1;
}
