/**
 * @file gravity_ff.c
 * @brief 云台重力矩前馈 (2026-12-19 实测 m*l 参数)
 *
 * q_wxyz 为 body->world 四元数 (INS_GetQuaternion()).
 * 世界重力/比力向量按文档取 [0,0,-g] (NWU Z 向上), g_b = R(q)^T * [0,0,-g].
 * 质心 r_com=(l,0,0) (机体系 X 臂长).
 * 返回值是控制律需要叠加的重力矩前馈 (与 gimbal_model 方程 Jθ̈+Bθ̇+G+Fc=τ 同号):
 *   pitch 轴 (机体系 Y): G_pitch = -m*g*l*g_b[2] = +m*l*g*R33
 *   yaw 轴 (机身 Z 经 pitch 旋转到基座 yaw 轴): G_yaw = (r × m*g_b)·axis_yaw
 */
#include "gravity_ff.h"
#include "gimbal_config.h"
#include <math.h>

#define GIMBAL_GRAVITY 9.81f

/* g_b = R(q)^T * [0,0,-g], 四元数 q = (w,x,y,z) */
static void gravity_body(const float q[4], float gb[3])
{
    float w = q[0], x = q[1], y = q[2], z = q[3];
    float n2 = w * w + x * x + y * y + z * z;
    float inv = (isfinite(n2) && n2 > 1.0e-12f) ? 1.0f / sqrtf(n2) : 1.0f;
    w *= inv; x *= inv; y *= inv; z *= inv;
    float x2 = x * x, y2 = y * y;
    /* R 第三行: [2(xz-wy), 2(yz+wx), 1-2(x²+y²)]; gb_i = -g * R[2][i] */
    float r20 = 2.0f * (x * z - w * y);
    float r21 = 2.0f * (y * z + w * x);
    float r22 = 1.0f - 2.0f * (x2 + y2);
    gb[0] = -GIMBAL_GRAVITY * r20;
    gb[1] = -GIMBAL_GRAVITY * r21;
    gb[2] = -GIMBAL_GRAVITY * r22;
}

float GimbalGravityFF_Pitch(const float q_wxyz[4])
{
    float gb[3];
    gravity_body(q_wxyz, gb);
    /* G_pitch = -m*l*g_b[2], m*l 乘积来自 CFG_GIMBAL_MASS_PITCH*ARM. */
    return -CFG_GIMBAL_MASS_PITCH * CFG_GIMBAL_COM_ARM_PITCH * gb[2];
}

float GimbalGravityFF_Yaw(const float q_wxyz[4], const GimbalState_t *s)
{
    if (s == NULL)
        return 0.0f;
    float gb[3];
    gravity_body(q_wxyz, gb);
    /* 质心 r=(l,0,0) -> r×m*g_b = m*(0, -l*gb[2], l*gb[1])
     * 基座 yaw 轴在 pitch 机体系: R_y(pitch)^T * [0,0,1] = [-sin(p),0,cos(p)]. */
    float sp = sinf(s->pitch);
    float cp = cosf(s->pitch);
    float axis_x = -sp;
    float axis_z = cp;
    float gy = gb[1];
    float gz = gb[2];
    /* dot((0, -l*gz, l*gy), (axis_x,0,axis_z)) = l*gy*axis_z */
    (void)gz; (void)axis_x;
    return CFG_GIMBAL_MASS_PITCH * CFG_GIMBAL_COM_ARM_PITCH * gy * axis_z;
}
