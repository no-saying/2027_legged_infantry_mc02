/**
 * @file gimbal_control.c
 * @brief 云台 LQR + 计算力矩内环 (2026-12-19 接入)
 *
 * 坐标约定 (与 IMU/辨识一致):
 *   yaw  : CCW 为正 (顺时针负), body torque = +motor torque
 *   pitch: 低头为正 (抬头负), body torque = -motor torque
 * 模型: J*θ̈ + B*θ̇ + Fc*sign(θ̇) = τ_body + G_phys
 * 控制: θ̈_cmd = θ̈_des + k_pos*(θ_des-θ) + k_vel*(θ̇_des-θ̇)
 *       τ_body = J*θ̈_cmd + B*θ̇ + Fc*tanh(θ̇/eps) + G_ff
 *       G_ff = -G_phys (gravity_ff.c 返回值)
 */
#include "gimbal_control.h"
#include "gimbal_config.h"
#include "gimbal_lqr_ident_table.h"
#include "gimbal_lqr_gain.h"
#include "gravity_ff.h"
#include "ins_task.h"
#include "bsp_dwt.h"
#include "main.h"
#include <math.h>

/* 静摩擦前馈: 重装后 yaw Fc≈0.55 N·m, 若按 0.25 rad/s 的 tanh 过渡,
 * 小速度指令下前馈只有几 N·m 的零头, 位置误差必须攒到 Fc/Kp≈2~3° 才
 * 克服静摩擦, 表现为小幅度运动一卡一抖. 改为以参考角速度为主、小阈值
 * 迅速给满库伦前馈; 参考静止时用实测速度抑制残余滑动, 并加静音死区. */
#define GIMBAL_FRICTION_EPS_RADPS 0.004f   /* 小参考速度也快速建立满库伦前馈, 减小转向滞后 */
#define GIMBAL_FRICTION_MEAS_EPS_RADPS 0.25f
#define GIMBAL_FRICTION_CMD_DEADBAND_RADPS 0.004f
#define GIMBAL_FRICTION_MEAS_DEADBAND_RADPS 0.06f
#define GIMBAL_FRICTION_FF_GAIN 1.0f
/* 位置误差静摩擦前馈: 目标静止且速度低于死区时, 误差超过阈值后按
 * 误差方向补一部分 Coulomb 力矩, 加快破静摩擦、减小稳态残余和正弦
 * 过零/换向处的滞后; 误差很小/已运动时退化为普通库伦前馈. */
#define GIMBAL_FRICTION_POS_DEADBAND_RAD 0.0015f  /* ≈0.09° */
#define GIMBAL_FRICTION_POS_EPS_RAD 0.010f        /* ≈0.57° 内平滑给满 */
#define GIMBAL_FRICTION_POS_GAIN 0.50f  /* 不得超过静摩擦实测阈值, 防静止继电器振荡 */
#define GIMBAL_VEL_LPF_RC_S 0.0025f
/* 底盘基座 yaw 速率来自 CAN 0x311, 100Hz/1mrad 量化且本身有抖动;
 * 直接用于关节相对速度/库伦前馈会在静止时把 ±Fc 力矩来回翻转造成
 * 云台 yaw 轻微抖动。先 40ms 低通, 静止时用较大死区忽略残余噪声。 */
#define GIMBAL_BASE_VEL_LPF_RC_S 0.040f
#define GIMBAL_VREF_LPF_RC_S 0.005f   /* 原15ms: 减小摩擦前馈在正弦换向处的相位滞后 */
#define GIMBAL_INT_ERR_DEADBAND_RAD 0.003f   /* ≈0.17°: 降低稳态残余, 仍防静摩擦限环 */
#define GIMBAL_INT_ERR_MAX_RAD 0.060f        /* ≈3.4°: 大误差不积分, 防空程积分导致大超调 */
#define GIMBAL_INT_INTEG_VEL_GATE_RADPS 0.12f /* 快速运动时不积分, 防积分风卷 */
#define GIMBAL_INT_VEL_GATE_RADPS 0.12f
/* 参考轨迹在运动时冻结积分(不积分也不放掉), 只在目标近似静止时积分.
 * 否则正弦/视觉轨迹换向时位置误差会在峰值处持续积分, 反向时积分
 * 力矩仍顶着旧方向, 造成明显相位滞后和粘在峰值. */
#define GIMBAL_INT_REF_VEL_GATE_RADPS 0.008f
#define GIMBAL_I_LEAK_RC_S 0.15f

/* 可在线整定的参数默认取辨识/配置值 (修改后只在 Debug USB 命令 GC 时覆盖) */
static uint8_t s_tune_ready;
static float s_fc_pos[2];
static float s_fc_neg[2];
static float s_ki[2];
static float s_kp[2];
static float s_kv[2];
static uint8_t s_int_mode[2];

static float s_yaw_i_nm;
static float s_pitch_i_nm;
static float s_yaw_vel_f;
static float s_pitch_vel_f;
static float s_yaw_vref_f;
static float s_pitch_vref_f;
static float s_yaw_ref_last;
static float s_pitch_ref_last;
static float s_base_yaw_f;
static uint32_t s_dwt_cnt;
static uint8_t s_has_last;
static uint8_t s_base_yaw_init;

static float clamp_torque(float tau)
{
    if (!isfinite(tau))
        return 0.0f;
    if (tau > CFG_GIMBAL_TORQUE_LIMIT_NM)
        return CFG_GIMBAL_TORQUE_LIMIT_NM;
    if (tau < -CFG_GIMBAL_TORQUE_LIMIT_NM)
        return -CFG_GIMBAL_TORQUE_LIMIT_NM;
    return tau;
}

static float friction_ff(float fc_pos, float fc_neg,
                         float fs_pos, float fs_neg, float v_static,
                         float vel_cmd, float vel_meas, float pos_err)
{
    float x;
    float gain = GIMBAL_FRICTION_FF_GAIN;
    uint8_t from_pos_err = 0U;
    if (!isfinite(fc_pos) || !isfinite(fc_neg) ||
        !isfinite(fs_pos) || !isfinite(fs_neg) ||
        !isfinite(vel_cmd) || !isfinite(vel_meas))
        return 0.0f;
    /* 目标在动: 按参考速度方向快速建立库伦前馈, 小速度也能破静摩擦. */
    if (fabsf(vel_cmd) > GIMBAL_FRICTION_CMD_DEADBAND_RADPS)
    {
        x = vel_cmd / GIMBAL_FRICTION_EPS_RADPS;
    }
    else if (fabsf(vel_meas) > GIMBAL_FRICTION_MEAS_DEADBAND_RADPS)
    {
        x = vel_meas / GIMBAL_FRICTION_MEAS_EPS_RADPS;
    }
    else if (isfinite(pos_err) &&
             fabsf(pos_err) > GIMBAL_FRICTION_POS_DEADBAND_RAD)
    {
        float e = fabsf(pos_err) - GIMBAL_FRICTION_POS_DEADBAND_RAD;
        x = (pos_err > 0.0f ? e : -e) / GIMBAL_FRICTION_POS_EPS_RAD;
        gain = GIMBAL_FRICTION_POS_GAIN;
        from_pos_err = 1U;
    }
    else
    {
        return 0.0f;
    }
    if (x > 1.0f) x = 1.0f;
    if (x < -1.0f) x = -1.0f;
    /* 正/负方向阻力不同 (线缆/不对称摩擦), 按运动方向选库伦幅值. */
    float fc = (x >= 0.0f) ? fc_pos : fc_neg;
    float tau = gain * fc * tanhf(x);
    /* Stribeck 低速静摩擦补偿: 实际速度很低时提升到静摩擦 Fs,
     * 随速度增大按 exp(-(v/vs)^2) 衰减回库伦 Fc. 只用于速度控向分支,
     * 位置误差静止保持分支不加, 避免静止时继电器式振荡. */
    if (!from_pos_err && isfinite(v_static) && v_static > 1.0e-4f)
    {
        float fs = (x >= 0.0f) ? fs_pos : fs_neg;
        if (fs > fc)
        {
            float v = fabsf(vel_meas);
            float r = v / v_static;
            float boost = (fs - fc) * expf(-r * r);
            tau += gain * boost * tanhf(x);
        }
    }
    return tau;
}

static void tune_defaults(const GimbalIdentTable_t *id, const GimbalLqrTable_t *lqr)
{
    s_fc_pos[0] = CFG_GIMBAL_FC_YAW_POS;
    s_fc_neg[0] = CFG_GIMBAL_FC_YAW_NEG;
    s_fc_pos[1] = CFG_GIMBAL_FC_PITCH_POS;
    s_fc_neg[1] = CFG_GIMBAL_FC_PITCH_NEG;
    s_ki[0] = CFG_GIMBAL_KI_YAW;
    s_ki[1] = CFG_GIMBAL_KI_PITCH;
    s_kp[0] = lqr->yaw.k_pos;
    s_kp[1] = lqr->pitch.k_pos;
    s_kv[0] = lqr->yaw.k_vel;
    s_kv[1] = lqr->pitch.k_vel;
    s_int_mode[0] = 0U;
    s_int_mode[1] = 0U;
    (void)id;
    s_tune_ready = 1U;
}

void GimbalControl_SetTune(const float *p, uint8_t n)
{
    if (p == NULL || n < 12U)
        return;
    for (uint8_t i = 0U; i < 12U; i++)
        if (!isfinite(p[i]))
            return;
    if (!s_tune_ready)
        tune_defaults(GimbalIdent_Get(), GimbalLqrGain_Get());
    s_fc_pos[0] = fminf(fmaxf(p[0], 0.0f), 2.0f);
    s_fc_neg[0] = fminf(fmaxf(p[1], 0.0f), 2.0f);
    s_fc_pos[1] = fminf(fmaxf(p[2], 0.0f), 2.0f);
    s_fc_neg[1] = fminf(fmaxf(p[3], 0.0f), 2.0f);
    s_ki[0] = fminf(fmaxf(p[4], 0.0f), 200.0f);
    s_ki[1] = fminf(fmaxf(p[5], 0.0f), 200.0f);
    s_kp[0] = fminf(fmaxf(p[6], 0.0f), 2000.0f);
    s_kv[0] = fminf(fmaxf(p[7], 0.0f), 150.0f);
    s_kp[1] = fminf(fmaxf(p[8], 0.0f), 2000.0f);
    s_kv[1] = fminf(fmaxf(p[9], 0.0f), 150.0f);
    s_int_mode[0] = (p[10] < 0.5f) ? 0U : ((p[10] < 1.5f) ? 1U : 2U);
    s_int_mode[1] = (p[11] < 0.5f) ? 0U : ((p[11] < 1.5f) ? 1U : 2U);
    s_yaw_i_nm = 0.0f;
    s_pitch_i_nm = 0.0f;
}

static void integral_step(uint8_t axis, float e, float vel, uint8_t ref_static,
                          float dt, float *i_nm, float i_limit)
{
    if (!isfinite(e) || !isfinite(vel))
        return;
    if (fabsf(e) > GIMBAL_INT_ERR_DEADBAND_RAD &&
        fabsf(e) < GIMBAL_INT_ERR_MAX_RAD)
    {
        uint8_t active;
        if (s_int_mode[axis] == 0U)
            active = (fabsf(vel) < GIMBAL_INT_INTEG_VEL_GATE_RADPS) ? 1U : 0U;
        else if (s_int_mode[axis] == 1U)
            active = ref_static;
        else
            active = 1U;
        if (active)
        {
            *i_nm += s_ki[axis] * e * dt;
            if (*i_nm > i_limit) *i_nm = i_limit;
            if (*i_nm < -i_limit) *i_nm = -i_limit;
            return;
        }
        if (s_int_mode[axis] == 1U && !ref_static)
            return; /* 运动时冻结, 保留偏置补偿 */
    }
    else if (s_int_mode[axis] == 1U && !ref_static)
    {
        return;
    }
    *i_nm *= expf(-dt / GIMBAL_I_LEAK_RC_S);
}

void GimbalControl_Reset(void)
{
    s_yaw_i_nm = 0.0f;
    s_pitch_i_nm = 0.0f;
    s_yaw_vel_f = 0.0f;
    s_pitch_vel_f = 0.0f;
    s_yaw_vref_f = 0.0f;
    s_pitch_vref_f = 0.0f;
    s_yaw_ref_last = 0.0f;
    s_pitch_ref_last = 0.0f;
    s_base_yaw_f = 0.0f;
    s_has_last = 0U;
    s_base_yaw_init = 0U;
}

void GimbalControl_Init(void)
{
    GimbalControl_Reset();
}

void GimbalControl_Update(GimbalContext *ctx)
{
    if (ctx == NULL)
        return;
    const GimbalIdentTable_t *id = GimbalIdent_Get();
    const GimbalLqrTable_t *lqr = GimbalLqrGain_Get();
    if (id == NULL || lqr == NULL)
    {
        ctx->torque_cmd.yaw = 0.0f;
        ctx->torque_cmd.pitch = 0.0f;
        return;
    }
    if (!s_tune_ready)
        tune_defaults(id, lqr);
    const float *q = INS_GetQuaternion();
    float g_yaw = (q != NULL) ? GimbalGravityFF_Yaw(q, &ctx->state) : 0.0f;
    float g_pitch = (q != NULL) ? GimbalGravityFF_Pitch(q) : 0.0f;

    float dt = CFG_GIMBAL_CTRL_PERIOD_S;
    if (s_has_last)
    {
        DWT_Ensure();
        dt = DWT_GetDeltaT(&s_dwt_cnt);
        if (!isfinite(dt) || dt <= 0.0003f || dt > 0.02f)
            dt = CFG_GIMBAL_CTRL_PERIOD_S;
    }
    else
    {
        DWT_Ensure();
        s_dwt_cnt = DWT->CYCCNT;
        s_yaw_vel_f = ctx->state.yaw_dot;
        s_pitch_vel_f = ctx->state.pitch_dot;
        s_yaw_ref_last = ctx->ref.yaw.pos;
        s_pitch_ref_last = ctx->ref.pitch.pos;
    }
    s_has_last = 1U;
    float alpha = dt / (GIMBAL_VEL_LPF_RC_S + dt);
    s_yaw_vel_f += alpha * (ctx->state.yaw_dot - s_yaw_vel_f);
    s_pitch_vel_f += alpha * (ctx->state.pitch_dot - s_pitch_vel_f);
    float vy = s_yaw_vel_f;
    float vp = s_pitch_vel_f;
    /* 关节相对基座速度: 辨识的 B/Fc 是电机相对基座转动时的粘滞/库伦摩擦.
     * 小陀螺底盘以 Ω 自转、云台稳在世界航向时, 绝对 yaw 角速度≈0 而
     * 关节相对角速度 = -Ω; 用相对速度做 B/Fc 前馈可补掉约
     * Fc + B*Ω ≈ 0.55 + 0.064*1.5 ≈ 0.65 N·m, 避免靠积分/误差硬顶. */
    float base_yaw_raw = ctx->base.yaw_dot;
    if (!isfinite(base_yaw_raw)) base_yaw_raw = 0.0f;
    if (!s_base_yaw_init)
    {
        s_base_yaw_f = base_yaw_raw;
        s_base_yaw_init = 1U;
    }
    else
    {
        float ab = dt / (GIMBAL_BASE_VEL_LPF_RC_S + dt);
        s_base_yaw_f += ab * (base_yaw_raw - s_base_yaw_f);
    }
    float base_yaw = s_base_yaw_f;
    float yaw_rel_meas = vy - base_yaw;
    /* 目标指令速度单独作为 vel_cmd, 只反映云台指令运动; 不再把
     * 带噪声的底盘 yaw 速率减进 vel_cmd, 否则静止时会被尖锐的
     * 库伦前馈当成高速指令来回翻转 ±Fc。底盘自转时的摩擦前馈
     * 由低通后的 yaw_rel_meas 连续补上 (高速时同样饱和到满 Fc)。 */
    float yaw_rel_cmd = s_yaw_vref_f;
    /* 参考角速度 (目标斜坡/视觉轨迹) 低通: 仅用于摩擦前馈, 提前给静摩擦
     * 方向力矩, 避免缓慢运动时 stick-slip 一卡一卡; 不改变 LQR 阻尼目标. */
    float alpha_v = dt / (GIMBAL_VREF_LPF_RC_S + dt);
    float raw_v_yaw = ctx->ref.yaw.vel;
    float raw_v_pitch = ctx->ref.pitch.vel;
    if (fabsf(raw_v_yaw) < 1.0e-4f)
        raw_v_yaw = (ctx->ref.yaw.pos - s_yaw_ref_last) / dt;
    if (fabsf(raw_v_pitch) < 1.0e-4f)
        raw_v_pitch = (ctx->ref.pitch.pos - s_pitch_ref_last) / dt;
    s_yaw_ref_last = ctx->ref.yaw.pos;
    s_pitch_ref_last = ctx->ref.pitch.pos;
    if (!isfinite(raw_v_yaw)) raw_v_yaw = 0.0f;
    if (!isfinite(raw_v_pitch)) raw_v_pitch = 0.0f;
    if (raw_v_yaw > 2.0f) raw_v_yaw = 2.0f;
    if (raw_v_yaw < -2.0f) raw_v_yaw = -2.0f;
    if (raw_v_pitch > 2.0f) raw_v_pitch = 2.0f;
    if (raw_v_pitch < -2.0f) raw_v_pitch = -2.0f;
    s_yaw_vref_f += alpha_v * (raw_v_yaw - s_yaw_vref_f);
    s_pitch_vref_f += alpha_v * (raw_v_pitch - s_pitch_vref_f);

    /* yaw */
    float e_yaw = ctx->ref.yaw.pos - ctx->state.yaw;
    float ed_yaw = ctx->ref.yaw.vel - vy;
    uint8_t yaw_ref_static = fabsf(s_yaw_vref_f) < GIMBAL_INT_REF_VEL_GATE_RADPS &&
                             fabsf(vy) < GIMBAL_INT_INTEG_VEL_GATE_RADPS;
    if (isfinite(e_yaw) && isfinite(ed_yaw))
        integral_step(0U, e_yaw, vy, yaw_ref_static, dt,
                      &s_yaw_i_nm, CFG_GIMBAL_I_LIMIT_YAW_NM);
    float yaw_ddot = ctx->ref.yaw.acc
                     + s_kp[0] * e_yaw
                     + s_kv[0] * ed_yaw;
    float tau_yaw = id->yaw.J * yaw_ddot
                    + id->yaw.B * yaw_rel_meas
                    + friction_ff(s_fc_pos[0], s_fc_neg[0],
                                  s_fc_pos[0], s_fc_neg[0], 0.0f,
                                  yaw_rel_cmd, yaw_rel_meas, e_yaw)
                    + g_yaw + s_yaw_i_nm;

    /* pitch */
    float e_pitch = ctx->ref.pitch.pos - ctx->state.pitch;
    float ed_pitch = ctx->ref.pitch.vel - vp;
    uint8_t pitch_ref_static = fabsf(s_pitch_vref_f) < GIMBAL_INT_REF_VEL_GATE_RADPS &&
                               fabsf(vp) < GIMBAL_INT_INTEG_VEL_GATE_RADPS;
    if (isfinite(e_pitch) && isfinite(ed_pitch))
        integral_step(1U, e_pitch, vp, pitch_ref_static, dt,
                      &s_pitch_i_nm, CFG_GIMBAL_I_LIMIT_PITCH_NM);
    float pitch_ddot = ctx->ref.pitch.acc
                       + s_kp[1] * e_pitch
                       + s_kv[1] * ed_pitch;
    float tau_pitch = id->pitch.J * pitch_ddot
                      + id->pitch.B * vp
                      + friction_ff(s_fc_pos[1], s_fc_neg[1],
                                    CFG_GIMBAL_FS_PITCH_POS,
                                    CFG_GIMBAL_FS_PITCH_NEG,
                                    CFG_GIMBAL_VS_PITCH,
                                    s_pitch_vref_f, vp, e_pitch)
                      + g_pitch + s_pitch_i_nm;

    /* 参考速度相位超前前馈: 只叠加前馈, 不改变闭环增益/极点. */
    {
        float ly = CFG_GIMBAL_LEAD_YAW_NM_PER_RADPS * s_yaw_vref_f;
        float lp = CFG_GIMBAL_LEAD_PITCH_NM_PER_RADPS * s_pitch_vref_f;
        if (ly > CFG_GIMBAL_LEAD_LIMIT_NM) ly = CFG_GIMBAL_LEAD_LIMIT_NM;
        if (ly < -CFG_GIMBAL_LEAD_LIMIT_NM) ly = -CFG_GIMBAL_LEAD_LIMIT_NM;
        if (lp > CFG_GIMBAL_LEAD_LIMIT_NM) lp = CFG_GIMBAL_LEAD_LIMIT_NM;
        if (lp < -CFG_GIMBAL_LEAD_LIMIT_NM) lp = -CFG_GIMBAL_LEAD_LIMIT_NM;
        if (isfinite(ly)) tau_yaw += ly;
        if (isfinite(lp)) tau_pitch += lp;
    }
    ctx->torque_cmd.yaw = clamp_torque(tau_yaw);
    ctx->torque_cmd.pitch = clamp_torque(tau_pitch);
}
