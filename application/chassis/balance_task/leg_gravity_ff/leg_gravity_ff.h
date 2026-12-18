/**
 * @file leg_gravity_ff.h
 * @brief 闭合五杆腿的重力前馈: 由连杆动力学导出 (F_l, M_theta) 两个分量
 *
 * 原腿长环只补偿了"机体重量沿腿方向"的竖向力 W/cos(theta), 漏掉了:
 *   1) 腿自身质心不在髋-轮连线上 (三角形 lb/phi_b), 自重对腿长广义力和
 *      摆角广义力都有贡献, 且 phi_b(l) 随腿长变化很大 (dphi_b/dl ~ -4 rad/m);
 *   2) 地面反力的广义力是 N*cos(theta), 不是 N/cos(theta) (后者是两力杆
 *      假设, 而本机构髋关节有摆矩, 不是两力杆);
 *   3) 竖向地面反力对髋的摆矩 -N*l*sin(theta), 旧代码完全没给。
 *
 * 推导 (髋为原点, e_l 由髋指向轮, theta>0 腿向后):
 *   r_W = l*e_l,          e_l = (-sin t, -cos t)
 *   r_C = -lb*(sin(t+phi_b), cos(t+phi_b))     (腿质心, 三角形余弦定理)
 *   Q_a = F_ext · d r / d a
 *   F_l = -Q_l(地面) - Q_l(自重) = N cos t
 *         - m_l g [lb' cos(t+phi_b) - lb sin(t+phi_b) phi_b']
 *         - m_w g cos t
 *   M_t = -Q_t(地面) - Q_t(自重) = -N l sin t
 *         + g [m_l lb sin(t+phi_b) + m_w l sin t]
 * 其中 N = (0.5*m_body + m_leg + m_wheel) g 为单腿竖向地面反力。
 * theta=0 时 M_t = m_l g lb sin(phi_b) ~ 0.7 N·m, 与模型配平表
 * model_ud[2]/[3] ~ 0.8 N·m 同量级, 符号一致 (交叉验证)。
 *
 * 注意: MATURE 的 LQR 已经通过 u_d 配平了 theta=0 附近的自重摆矩,
 * 那里不要重复叠加本模块的 moment_theta; 恢复/起身阶段没有 u_d,
 * 应叠加。
 */
#ifndef CHASSIS_LEG_GRAVITY_FF_H
#define CHASSIS_LEG_GRAVITY_FF_H

#include "chassis_def.h"

typedef struct
{
    float force_l;      /* N,   虚拟腿长广义力, 正 = 外撑 */
    float moment_theta; /* N·m, 虚拟摆矩, 正 = theta 增大(腿向后) */
    float load_force;   /* N,   地面反力项 (N cos t) */
    float self_force;   /* N,   腿自重项 */
    float load_moment;  /* N·m, 地面反力摆矩 (-N l sin t) */
    float self_moment;  /* N·m, 腿自重摆矩 */
    float lb;           /* m,   髋 -> 腿质心距离 (调试) */
    float phi_b;        /* rad, 髋-质心连线与腿轴夹角 (调试) */
} LegGravityFF_t;

/**
 * @brief 计算一侧腿在给定姿态下的重力前馈
 * @param length       虚拟腿长 l, m (内部钳到 [0.100, 0.330])
 * @param swing_world  腿相对世界系的摆角 theta = swing - body_pitch, rad
 * @param load_n       单腿竖向地面反力 N, N
 * @param out          输出 (force_l, moment_theta 及分解项)
 * @return 0 成功, -1 参数非法
 */
int LegGravityFeedforward(float length, float swing_world, float load_n,
                          LegGravityFF_t *out);

#endif /* CHASSIS_LEG_GRAVITY_FF_H */
