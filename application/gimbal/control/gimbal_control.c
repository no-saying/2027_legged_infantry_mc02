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
#include "main.h"
#include <math.h>

/* 静摩擦前馈: 重装后 yaw Fc≈0.55 N·m, 若按 0.25 rad/s 的 tanh 过渡,
 * 小速度指令下前馈只有几 N·m 的零头, 位置误差必须攒到 Fc/Kp≈2~3° 才
 * 克服静摩擦, 表现为小幅度运动一卡一抖. 改为以参考角速度为主、小阈值
 * 迅速给满库伦前馈; 参考静止时用实测速度抑制残余滑动, 并加静音死区. */
#define GIMBAL_FRICTION_EPS_RADPS 0.015f
#define GIMBAL_FRICTION_MEAS_EPS_RADPS 0.20f
#define GIMBAL_FRICTION_CMD_DEADBAND_RADPS 0.004f
#define GIMBAL_FRICTION_MEAS_DEADBAND_RADPS 0.03f
#define GIMBAL_FRICTION_FF_GAIN 1.0f
#define GIMBAL_VEL_LPF_RC_S 0.0025f
#define GIMBAL_VREF_LPF_RC_S 0.015f
#define GIMBAL_INT_ERR_DEADBAND_RAD 0.006f   /* ≈0.34°: 小误差不积分, 防静摩擦限环 */
#define GIMBAL_INT_VEL_GATE_RADPS 0.12f
#define GIMBAL_I_LEAK_RC_S 0.15f

static float s_yaw_i_nm;
static float s_pitch_i_nm;
static float s_yaw_vel_f;
static float s_pitch_vel_f;
static float s_yaw_vref_f;
static float s_pitch_vref_f;
static float s_yaw_ref_last;
static float s_pitch_ref_last;
static uint32_t s_last_ms;
static uint8_t s_has_last;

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

static float friction_ff(float fc, float vel_cmd, float vel_meas)
{
    float v;
    if (!isfinite(fc) || !isfinite(vel_cmd) || !isfinite(vel_meas))
        return 0.0f;
    /* 目标在动: 按参考速度方向快速建立库伦前馈, 小速度也能破静摩擦. */
    if (fabsf(vel_cmd) > GIMBAL_FRICTION_CMD_DEADBAND_RADPS)
        v = vel_cmd;
    else if (fabsf(vel_meas) > GIMBAL_FRICTION_MEAS_DEADBAND_RADPS)
        v = vel_meas;
    else
        return 0.0f;
    {
        float x = v / ((fabsf(vel_cmd) > GIMBAL_FRICTION_CMD_DEADBAND_RADPS)
                           ? GIMBAL_FRICTION_EPS_RADPS
                           : GIMBAL_FRICTION_MEAS_EPS_RADPS);
        if (x > 1.0f) x = 1.0f;
        if (x < -1.0f) x = -1.0f;
        return GIMBAL_FRICTION_FF_GAIN * fc * tanhf(x);
    }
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
    s_has_last = 0U;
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
    const float *q = INS_GetQuaternion();
    float g_yaw = (q != NULL) ? GimbalGravityFF_Yaw(q, &ctx->state) : 0.0f;
    float g_pitch = (q != NULL) ? GimbalGravityFF_Pitch(q) : 0.0f;

    uint32_t now = HAL_GetTick();
    float dt = 0.005f;
    if (s_has_last)
    {
        uint32_t dm = (uint32_t)(now - s_last_ms);
        if (dm > 0U && dm < 50U)
            dt = (float)dm * 0.001f;
    }
    else
    {
        s_yaw_vel_f = ctx->state.yaw_dot;
        s_pitch_vel_f = ctx->state.pitch_dot;
        s_yaw_ref_last = ctx->ref.yaw.pos;
        s_pitch_ref_last = ctx->ref.pitch.pos;
    }
    s_has_last = 1U;
    s_last_ms = now;
    float alpha = dt / (GIMBAL_VEL_LPF_RC_S + dt);
    s_yaw_vel_f += alpha * (ctx->state.yaw_dot - s_yaw_vel_f);
    s_pitch_vel_f += alpha * (ctx->state.pitch_dot - s_pitch_vel_f);
    float vy = s_yaw_vel_f;
    float vp = s_pitch_vel_f;
    /* 关节相对基座速度: 辨识的 B/Fc 是电机相对基座转动时的粘滞/库伦摩擦.
     * 小陀螺底盘以 Ω 自转、云台稳在世界航向时, 绝对 yaw 角速度≈0 而
     * 关节相对角速度 = -Ω; 用相对速度做 B/Fc 前馈可补掉约
     * Fc + B*Ω ≈ 0.55 + 0.064*1.5 ≈ 0.65 N·m, 避免靠积分/误差硬顶. */
    float base_yaw = ctx->base.yaw_dot;
    if (!isfinite(base_yaw)) base_yaw = 0.0f;
    float yaw_rel_meas = vy - base_yaw;
    float yaw_rel_cmd = s_yaw_vref_f - base_yaw;
    /* 参考角速度 (目标斜坡/视觉轨迹) 低通: 仅用于摩擦前馈, 提前给静摩擦
     * 方向力矩, 避免缓慢运动时 stick-slip 一卡一卡; 不改变 LQR 阻尼目标. */
    float alpha_v = dt / (GIMBAL_VREF_LPF_RC_S + dt);
    float raw_v_yaw = (ctx->ref.yaw.pos - s_yaw_ref_last) / dt;
    float raw_v_pitch = (ctx->ref.pitch.pos - s_pitch_ref_last) / dt;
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
    if (isfinite(e_yaw) && isfinite(ed_yaw))
    {
        if (fabsf(e_yaw) > GIMBAL_INT_ERR_DEADBAND_RAD || fabsf(vy) > GIMBAL_INT_VEL_GATE_RADPS)
        {
            s_yaw_i_nm += CFG_GIMBAL_KI_YAW * e_yaw * dt;
            if (s_yaw_i_nm > CFG_GIMBAL_I_LIMIT_YAW_NM)
                s_yaw_i_nm = CFG_GIMBAL_I_LIMIT_YAW_NM;
            if (s_yaw_i_nm < -CFG_GIMBAL_I_LIMIT_YAW_NM)
                s_yaw_i_nm = -CFG_GIMBAL_I_LIMIT_YAW_NM;
        }
        else
        {
            s_yaw_i_nm *= expf(-dt / GIMBAL_I_LEAK_RC_S);
        }
    }
    float yaw_ddot = ctx->ref.yaw.acc
                     + lqr->yaw.k_pos * e_yaw
                     + lqr->yaw.k_vel * ed_yaw;
    float tau_yaw = id->yaw.J * yaw_ddot
                    + id->yaw.B * yaw_rel_meas
                    + friction_ff(id->yaw.Fc, yaw_rel_cmd, yaw_rel_meas)
                    + g_yaw + s_yaw_i_nm;

    /* pitch */
    float e_pitch = ctx->ref.pitch.pos - ctx->state.pitch;
    float ed_pitch = ctx->ref.pitch.vel - vp;
    if (isfinite(e_pitch) && isfinite(ed_pitch))
    {
        if (fabsf(e_pitch) > GIMBAL_INT_ERR_DEADBAND_RAD || fabsf(vp) > GIMBAL_INT_VEL_GATE_RADPS)
        {
            s_pitch_i_nm += CFG_GIMBAL_KI_PITCH * e_pitch * dt;
            if (s_pitch_i_nm > CFG_GIMBAL_I_LIMIT_PITCH_NM)
                s_pitch_i_nm = CFG_GIMBAL_I_LIMIT_PITCH_NM;
            if (s_pitch_i_nm < -CFG_GIMBAL_I_LIMIT_PITCH_NM)
                s_pitch_i_nm = -CFG_GIMBAL_I_LIMIT_PITCH_NM;
        }
        else
        {
            s_pitch_i_nm *= expf(-dt / GIMBAL_I_LEAK_RC_S);
        }
    }
    float pitch_ddot = ctx->ref.pitch.acc
                       + lqr->pitch.k_pos * e_pitch
                       + lqr->pitch.k_vel * ed_pitch;
    float tau_pitch = id->pitch.J * pitch_ddot
                      + id->pitch.B * vp
                      + friction_ff(id->pitch.Fc, s_pitch_vref_f, vp)
                      + g_pitch + s_pitch_i_nm;

    ctx->torque_cmd.yaw = clamp_torque(tau_yaw);
    ctx->torque_cmd.pitch = clamp_torque(tau_pitch);
}
