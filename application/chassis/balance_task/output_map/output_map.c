/**
 * @file output_map.c
 * @brief 输出链实现
 */
#include "output_map.h"
#include "leg_kinematics.h"
#include "joint_calibration.h"
#include "wheel_odometry.h"
#include <math.h>

#define JOINT_TORQUE_MAX 30.0f
/* 摆矩+腿长解耦矩在关节空间最多用到 30-3=27 N·m: 给腿长环留 3 N·m
 * (10%) 余量, 避免腿长力变化时被摆矩抢满限幅后突然掉腿长。
 * 5 N·m 余量在 315mm 长腿配平处过紧 (总矩 ~26 N·m 被压边, 姿态偏 19°). */
#ifndef JOINT_TORQUE_LEN_RESERVE
#define JOINT_TORQUE_LEN_RESERVE 3.0f
#endif

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* 低速轮阻尼: 抑制静止/LQR 下 ~12.7 Hz 轮-腿极限环, 高速自动淡出以保留
 * 小陀螺/上台阶的 ±3 N·m 轮矩余量。作用于虚拟轮矩(正=前进), 基于输出轴
 * 角速度。默认参数按新模型仿真标定: |ω|<=0.5 rad/s 生效, 1.5 rad/s 以上
 * 关闭, 阻尼上限 0.25 N·m。 */
#ifndef WHEEL_LOW_SPEED_DAMP_B
#define WHEEL_LOW_SPEED_DAMP_B    0.4f
#endif
#ifndef WHEEL_LOW_SPEED_DAMP_WLO
#define WHEEL_LOW_SPEED_DAMP_WLO  0.5f
#endif
#ifndef WHEEL_LOW_SPEED_DAMP_WHI
#define WHEEL_LOW_SPEED_DAMP_WHI  1.5f
#endif
#ifndef WHEEL_LOW_SPEED_DAMP_TMAX
#define WHEEL_LOW_SPEED_DAMP_TMAX 0.25f
#endif
#ifndef WHEEL_LOW_SPEED_DAMP_MAX
#define WHEEL_LOW_SPEED_DAMP_MAX  3.0f
#endif

static float wheel_with_low_speed_damp(int side, const DJIMotorInstance *motor,
                                       float cmd)
{
    float ratio, omega, a, mag, tau;
    if (!motor || !isfinite(cmd))
        return cmd;
    ratio = DJIMotorOutputReductionRatio(motor);
    if (!(ratio > 1.0e-3f))
        return cmd;
    /* 前向角速度约定与 WheelOdometry 一致: 输出轴 rad/s * 方向符号。 */
    omega = motor->measure.speed_aps * (0.017453292519943295f / ratio);
    omega *= (side == 0) ? WHEEL_DIR_SIGN_LEFT : WHEEL_DIR_SIGN_RIGHT;
    if (!isfinite(omega))
        return cmd;
    a = fabsf(omega);
    if (a <= 1.0e-9f || a >= WHEEL_LOW_SPEED_DAMP_WHI)
        return cmd;
    mag = WHEEL_LOW_SPEED_DAMP_B * a;
    if (mag > WHEEL_LOW_SPEED_DAMP_TMAX)
        mag = WHEEL_LOW_SPEED_DAMP_TMAX;
    if (a > WHEEL_LOW_SPEED_DAMP_WLO)
        mag *= (WHEEL_LOW_SPEED_DAMP_WHI - a) /
               (WHEEL_LOW_SPEED_DAMP_WHI - WHEEL_LOW_SPEED_DAMP_WLO);
    tau = -copysignf(mag, omega);
    cmd += tau;
    /* 只在阻尼介入时守住虚拟轮矩限幅, 避免低速饱和命令被推出 3 N·m。 */
    if (tau != 0.0f)
        cmd = clampf(cmd, -WHEEL_LOW_SPEED_DAMP_MAX, WHEEL_LOW_SPEED_DAMP_MAX);
    return cmd;
}

/* 限定单关节上摆矩系数 a 对应的 m 可行区间, 使 |base + a*m| <= limit。 */
static void swing_interval(float base, float a, float limit,
                           float *lo, float *hi)
{
    float b1, b2;
    if (fabsf(a) < 1.0e-6f)
        return;
    b1 = (-limit - base) / a;
    b2 = (limit - base) / a;
    if (b1 > b2)
    {
        float t = b1;
        b1 = b2;
        b2 = t;
    }
    if (b1 > *lo) *lo = b1;
    if (b2 < *hi) *hi = b2;
}

/* 腿长力 F 优先占用关节力矩; 腿长解耦矩与摆矩合成同一个总摆矩 m,
 * 只允许在剩余关节余量内取值。
 * - F 单独产生的关节力矩 <= budget 时, 总关节力矩不超过 budget
 *   (= JOINT_TORQUE_MAX - JOINT_TORQUE_LEN_RESERVE), 给腿长环留余量;
 * - F 单独已超过 budget 时, 最多允许到 JOINT_TORQUE_MAX, 且不允许
 *   继续增大关节负载 (能在限幅内通过 m 抵消时优先减小);
 * - 腿长解耦矩 m_len 与摆矩 m_swing 一起参与约束: 两者本就在同一广义
 *   摆矩通道, 合并后不会出现"解耦矩先占满、LQR 归零"或反之的偏置。
 */
static float limit_leg_moment(float force_l, float m_des,
                              const float jac[2][2])
{
    const float budget = JOINT_TORQUE_MAX - JOINT_TORQUE_LEN_RESERVE;
    float tau_f = jac[0][0] * force_l;
    float tau_r = jac[0][1] * force_l;
    float base_max = fmaxf(fabsf(tau_f), fabsf(tau_r));
    float limit = fmaxf(budget, base_max);
    float lo = -1.0e9f, hi = 1.0e9f;
    float af = jac[1][0], ar = jac[1][1];

    if (limit > JOINT_TORQUE_MAX)
        limit = JOINT_TORQUE_MAX;
    swing_interval(tau_f, af, limit, &lo, &hi);
    swing_interval(tau_r, ar, limit, &lo, &hi);
    if (lo <= hi)
        return clampf(m_des, lo, hi);

    /* 两关节约束冲突 (力本身已无法通过单个 m 同时压回限幅):
     * 取候选端点/期望值中最大关节力矩最小的一个, 避免凭空放大负载。 */
    {
        float c[4];
        int n = 0, k;
        float best = m_des, best_max = fmaxf(fabsf(tau_f + af * m_des),
                                            fabsf(tau_r + ar * m_des));
        if (fabsf(af) > 1.0e-6f)
        {
            c[n++] = (-limit - tau_f) / af;
            c[n++] = (limit - tau_f) / af;
        }
        if (fabsf(ar) > 1.0e-6f)
        {
            c[n++] = (-limit - tau_r) / ar;
            c[n++] = (limit - tau_r) / ar;
        }
        for (k = 0; k < n; ++k)
        {
            float v = fmaxf(fabsf(tau_f + af * c[k]),
                            fabsf(tau_r + ar * c[k]));
            if (v < best_max)
            {
                best_max = v;
                best = c[k];
            }
        }
        return best;
    }
}

/* (l, θ) 耦合解耦系数 k(l), 单位 N·m/N。
 *
 * 腿长力 F 与摆矩 M 通过 (l,θ) 质量矩阵的非对角项耦合:
 *     [l̈; θ̈] = M_y⁻¹ [F; M]
 * 只给 F(F=80N 撑腿)会产生 3~5 rad/s² 的 θ̈, 腿被甩出去。
 * 要"动腿长但摆角不变", 必须同时施加 M_comp = k(l)·F 使 θ̈=0:
 *     k(l) = -(M_y⁻¹)[1][0] / (M_y⁻¹)[1][1]
 * 由 mujoco 有限差分实测并二次拟合 (0.15~0.30m)。 */
static float couple_k(float l)
{
    if (l < 0.125f) l = 0.125f;
    if (l > 0.330f) l = 0.330f;
    return 9.7898608f * l * l * l - 10.2224737f * l * l
         + 2.9211255f * l - 0.3193604f;
}

/* 反方向解耦系数 k2(l): 给摆矩 M 时补偿腿长力 F_comp = k2(l)·M, 使 l̈=0。
 * k2 = -(∂θ̈/∂F)/(∂l̈/∂F)。实测 ∂l̈/∂F 在 0.26m 以上变为负值(模型不可信),
 * 因此只取 0.15~0.23 的实测值做线性插值, 并对结果限幅。 */
static float couple_k2(float l)
{
    /* 实测点: 0.15:-2.67  0.18:-1.78  0.20:-2.97  0.23:-6.36 */
    static const float lt[4] = {0.15f, 0.18f, 0.20f, 0.23f};
    static const float kt[4] = {-2.671f, -1.777f, -2.967f, -6.357f};
    float k;
    int i;
    if (l <= lt[0]) k = kt[0];
    else if (l >= lt[3]) k = kt[3];
    else
    {
        k = kt[3];
        for (i = 0; i < 3; i++)
        {
            if (l < lt[i + 1])
            {
                float t = (l - lt[i]) / (lt[i + 1] - lt[i]);
                k = kt[i] + t * (kt[i + 1] - kt[i]);
                break;
            }
        }
    }
    if (k < -8.0f) k = -8.0f;
    if (k > -0.5f) k = -0.5f;
    /* 目前关闭: 实测 k2(l) 在 0.18~0.23 非单调 (-1.78/-2.97/-6.36),
     * 补偿在 0.20m 以上反而使 l̈ 从 +7.8 恶化到 -14, 不可用。
     * 摆矩对腿长的扰动改由腿长环自身抑制。等重新做机构辨识后再启用。 */
    (void)k;
    return 0.0f;
}

static OutputMapDebug_t g_dbg;

void OutputMap_Init(void)
{
    /* 无状态 */
}

void OutputMap_GetDebug(OutputMapDebug_t *out)
{
    if (out != 0)
        *out = g_dbg;
}

static int output_apply(const JointState_t *joints, const LegLengthCtrl_t *leg_ctrl,
                    const ChassisVirtualInput_t *u,
                    DJIMotorInstance *wheels[CHASSIS_WHEEL_NUM],
                    DMMotorInstance *legs[4], uint8_t enable, uint8_t rotary)
{
    float tau_front_l, tau_rear_l, tau_front_r, tau_rear_r;
    float tau_active[4], tau_id[4];
    int i;

    if (enable)
        memset(&g_dbg, 0, sizeof(g_dbg));
    if (!enable || joints == 0 || leg_ctrl == 0 || u == 0 ||
        wheels == 0 || legs == 0)
        return -1;
    if (rotary)
    {
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            if (!isfinite(leg_ctrl->force[i]) || !isfinite(u->leg_torque[i]) ||
                !isfinite(u->wheel_torque[i]))
                return -1;
        for (i = 0; i < 4; ++i)
            if (!isfinite(joints->q_active[i]) || !isfinite(joints->q_rate_active[i]))
                return -1;
    }

    /* 腿长/摆角动态解耦 (已拟合的 k(l)):
     * 机构质量矩阵非对角, 给腿长力 F 会同时产生 θ̈。按 k(l) 同时施加
     * M_comp = k(l)·F 抵消 F 对摆角的激励, 这样腿长环和摆角 PD 在
     * (l, θ) 坐标里互不打架。注意 k2 (M->l 方向) 实测非单调, 未启用。
     *
     * 关节空间优先级 (2026-12-15):
     *   腿长环的 F + 解耦/气弹簧补偿先占用关节力矩; 摆矩 u->leg_torque
     *   (LQR/恢复摆角 PD) 只能使用剩余余量, 且总关节力矩在未超余量预算
     *   (JOINT_TORQUE_MAX - JOINT_TORQUE_LEN_RESERVE) 内。这样大/长腿时
     *   摆矩不会把关节推到限幅而吃掉腿长力, 避免"某阶段突然掉腿长"。
     */
    {
        float l_r = joints->leg[LEG_SIDE_RIGHT].length;
        float l_l = joints->leg[LEG_SIDE_LEFT].length;
        float force_r = leg_ctrl->swing_only[LEG_SIDE_RIGHT] ? 0.0f
                                                              : leg_ctrl->force[LEG_SIDE_RIGHT];
        float force_l = leg_ctrl->swing_only[LEG_SIDE_LEFT] ? 0.0f
                                                             : leg_ctrl->force[LEG_SIDE_LEFT];
        float m_len_r = leg_ctrl->swing_only[LEG_SIDE_RIGHT] ? 0.0f
                                                              : leg_ctrl->gas_moment[LEG_SIDE_RIGHT];
        float m_len_l = leg_ctrl->swing_only[LEG_SIDE_LEFT] ? 0.0f
                                                             : leg_ctrl->gas_moment[LEG_SIDE_LEFT];
        LegVirtual_t kr, kl;

        /* 解耦补偿的输入力 (2026-12-16 短腿 LQR 修复):
         * LQR/加载配平阶段使用 LQR 表给出的静态支撑力 (support_trim 对应的
         * 轴向力), 而不是瞬时腿长环输出力 force (+ gas_force)。原因:
         *   - 配平/辨识的工作点是该静态支撑力, 此时该式与原 force+gas 完全
         *     一致 (稳态下 force+gas = gravity_ff = support_trim/cosθ_w);
         *   - 实车短腿交接时腿长环 transient / breakaway / assist 会把瞬时
         *     总腿力从 ~65N 拉到 160~190N, 原式于是产生 +10~+24 N·m 的
         *     正向解耦摆矩, 把 LQR 的 −12 N·m 摆矩抵消甚至反号, 腿反而向后
         *     摆并失去控制权限;
         *   - 改为按配平力计算后, LQR 摆矩不再被腿长环瞬时出力吃掉; 腿长环
         *     对摆角的扰动变成未补偿的小量, 由 LQR 摆角反馈吸收。
         * Recovery/DrawBack 没有 support_trim (为 0) 时仍退回瞬时
         * force + gas_force, 保持原起身解耦行为。 */
        {
            float fr = 0.0f, fl = 0.0f;
            if (!leg_ctrl->swing_only[LEG_SIDE_RIGHT])
            {
                fr = (isfinite(leg_ctrl->support_trim[LEG_SIDE_RIGHT]) &&
                      leg_ctrl->support_trim[LEG_SIDE_RIGHT] > 0.0f)
                         ? leg_ctrl->support_trim[LEG_SIDE_RIGHT] /
                           fmaxf(cosf(joints->leg[LEG_SIDE_RIGHT].swing -
                                      leg_ctrl->body_pitch), 0.5f)
                         : force_r + leg_ctrl->gas_force[LEG_SIDE_RIGHT];
                if (isfinite(l_r))
                    m_len_r -= couple_k(l_r) * fr;
            }
            else
            {
                m_len_r = 0.0f;
            }
            if (!leg_ctrl->swing_only[LEG_SIDE_LEFT])
            {
                fl = (isfinite(leg_ctrl->support_trim[LEG_SIDE_LEFT]) &&
                      leg_ctrl->support_trim[LEG_SIDE_LEFT] > 0.0f)
                         ? leg_ctrl->support_trim[LEG_SIDE_LEFT] /
                           fmaxf(cosf(joints->leg[LEG_SIDE_LEFT].swing -
                                      leg_ctrl->body_pitch), 0.5f)
                         : force_l + leg_ctrl->gas_force[LEG_SIDE_LEFT];
                if (isfinite(l_l))
                    m_len_l -= couple_k(l_l) * fl;
            }
            else
            {
                m_len_l = 0.0f;
            }
            (void)fr; (void)fl;
        }

        /* 当前右侧组映射假设: MJCF active[0]=thigh_R, active[1]=rocker_R1_joint */
        if (rotary)
        {
            LegKinematics_ForwardRotary(LEG_SIDE_RIGHT, joints->q_active[0], joints->q_active[1], &kr);
            LegKinematics_ForwardRotary(LEG_SIDE_LEFT, joints->q_active[2], joints->q_active[3], &kl);
        }
        else
        {
            LegKinematics_Forward(LEG_SIDE_RIGHT, joints->q_active[0], joints->q_active[1], &kr);
            /* 当前左侧组映射假设: MJCF active[2]=thigh_L, active[3]=rocker_L1_joint */
            LegKinematics_Forward(LEG_SIDE_LEFT, joints->q_active[2], joints->q_active[3], &kl);
        }

        if (kr.length < LEG_KIN_LEN_MIN * 0.5f)
        {
            tau_front_r = tau_rear_r = 0.0f;
        }
        else
        {
            float m_r = limit_leg_moment(force_r,
                                         m_len_r + u->leg_torque[LEG_SIDE_RIGHT],
                                         kr.jacobian);
            g_dbg.m_len[LEG_SIDE_RIGHT] = m_len_r;
            g_dbg.m_des[LEG_SIDE_RIGHT] = m_len_r + u->leg_torque[LEG_SIDE_RIGHT];
            g_dbg.m_lim[LEG_SIDE_RIGHT] = m_r;
            tau_front_r = kr.jacobian[0][0] * force_r + kr.jacobian[1][0] * m_r;
            tau_rear_r = kr.jacobian[0][1] * force_r + kr.jacobian[1][1] * m_r;
        }
        if (kl.length < LEG_KIN_LEN_MIN * 0.5f)
        {
            tau_front_l = tau_rear_l = 0.0f;
        }
        else
        {
            float m_l = limit_leg_moment(force_l,
                                         m_len_l + u->leg_torque[LEG_SIDE_LEFT],
                                         kl.jacobian);
            g_dbg.m_len[LEG_SIDE_LEFT] = m_len_l;
            g_dbg.m_des[LEG_SIDE_LEFT] = m_len_l + u->leg_torque[LEG_SIDE_LEFT];
            g_dbg.m_lim[LEG_SIDE_LEFT] = m_l;
            tau_front_l = kl.jacobian[0][0] * force_l + kl.jacobian[1][0] * m_l;
            tau_rear_l = kl.jacobian[0][1] * force_l + kl.jacobian[1][1] * m_l;
        }
    }

    tau_front_r = clampf(tau_front_r, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);
    tau_rear_r = clampf(tau_rear_r, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);
    tau_front_l = clampf(tau_front_l, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);
    tau_rear_l = clampf(tau_rear_l, -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);

    /* 过死点/关节硬限位保护 (放宽版, 2026-12-14):
     * 原版在 MATURE 91mm/摆角31° 时 rear 形状角出 [0.85,2.65] 就把腿力矩
     * 整段清零, 腿完全没力. 现放宽域和判据, 只拦真正"关节转但虚拟腿状态
     * 不动"的死点情形:
     *   1) 关节相对标定零点偏差 > 4.0 rad -> 清零;
     *   2) 旋转模式: 后关节形状角出 [0.55, 3.05] 或腿长出 [0.060, MAX+0.10] -> 清零;
     *   3) 关节速率 > 12 rad/s 且腿长速率 < 0.02 且摆角速率 < 0.15 -> 判过死点清零. */
    {
        float qref[4];
        int s;
        JointCalibration_GetActiveRef(qref);
        for (s = 0; s < CHASSIS_LEG_NUM; s++)
        {
            const LegState_t *lg = &joints->leg[s];
            int f = (s == LEG_SIDE_RIGHT) ? 0 : 2;
            int r = f + 1;
            int bad = 0;
            float *tf = (s == LEG_SIDE_RIGHT) ? &tau_front_r : &tau_front_l;
            float *tr = (s == LEG_SIDE_RIGHT) ? &tau_rear_r : &tau_rear_l;

            /* 静态域检查已移除: 91mm 折叠姿态实车腿长环输出 282N 但 q_rear
             * 出域, 腿力矩被清零 -> 腿完全不参与, 车坐地. 只保留动态死点判据. */
            if ((fabsf(joints->q_rate_active[f]) > 12.0f ||
                 fabsf(joints->q_rate_active[r]) > 12.0f) &&
                fabsf(lg->length_dot) < 0.02f && fabsf(lg->swing_dot) < 0.15f)
                bad = 1;
            if (bad)
            {
                *tf = 0.0f;
                *tr = 0.0f;
            }
        }
    }


    g_dbg.tau_front[LEG_SIDE_LEFT] = tau_front_l;
    g_dbg.tau_rear[LEG_SIDE_LEFT] = tau_rear_l;
    g_dbg.tau_front[LEG_SIDE_RIGHT] = tau_front_r;
    g_dbg.tau_rear[LEG_SIDE_RIGHT] = tau_rear_r;

    /* 当前采用的 MJCF 主动关节顺序 [thigh_R, rocker_R1_joint, thigh_L, rocker_L1_joint ] */
    tau_active[0] = tau_front_r;
    tau_active[1] = tau_rear_r;
    tau_active[2] = tau_front_l;
    tau_active[3] = tau_rear_l;

    /* 主动关节 -> 电机力矩, 输出 ID 顺序 [ID1, ID2, ID3, ID4] */
    JointCalibration_ActiveToMotorForce(tau_active, tau_id);
    /* 气弹簧: 只补前关节 (ID1 左前, ID2 右前), 电机空间直接叠加 */
    tau_id[0] += leg_ctrl->gas_front_torque[LEG_SIDE_LEFT];
    tau_id[1] += leg_ctrl->gas_front_torque[LEG_SIDE_RIGHT];

    for (i = 0; i < 4; i++)
    {
        DMMotorInstance *motor = legs[i];
        if (motor == 0)
            continue;
        /* 力矩直通: 内/外环全部 OPEN */
        motor->motor_settings.outer_loop_type = OPEN_LOOP;
        motor->motor_settings.close_loop_type = OPEN_LOOP;
        DMMotorSetRef(motor, clampf(tau_id[i], -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX));
        DMMotorEnable(motor);
    }

    for (i = 0; i < CHASSIS_WHEEL_NUM; i++)
    {
        /* 正的虚拟轮矩 = 前进。 */
        float sign = (i == 0) ? WHEEL_DIR_SIGN_LEFT : WHEEL_DIR_SIGN_RIGHT;
        if (wheels[i] != 0)
        {
            float wt = wheel_with_low_speed_damp(i, wheels[i],
                                                 u->wheel_torque[i]);
            DJIMotorSetTorque(wheels[i], wt * sign);
        }
    }
    return 0;
}

int OutputMap_ApplyJointTorque(const JointState_t *joints, const float tau_active_in[4],
                               const float wheel_torque[CHASSIS_WHEEL_NUM],
                               DJIMotorInstance *wheels[CHASSIS_WHEEL_NUM],
                               DMMotorInstance *legs[4], uint8_t enable)
{
    float tau_active[4], tau_id[4];
    int i;

    if (!enable || joints == 0 || tau_active_in == 0 || wheel_torque == 0 ||
        wheels == 0 || legs == 0)
        return -1;
    for (i = 0; i < 4; ++i)
    {
        if (!isfinite(tau_active_in[i]))
            return -1;
        tau_active[i] = clampf(tau_active_in[i], -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX);
    }
    JointCalibration_ActiveToMotorForce(tau_active, tau_id);
    for (i = 0; i < 4; i++)
    {
        if (legs[i] == 0)
            continue;
        legs[i]->motor_settings.outer_loop_type = OPEN_LOOP;
        legs[i]->motor_settings.close_loop_type = OPEN_LOOP;
        DMMotorSetRef(legs[i], clampf(tau_id[i], -JOINT_TORQUE_MAX, JOINT_TORQUE_MAX));
        DMMotorEnable(legs[i]);
    }
    for (i = 0; i < CHASSIS_WHEEL_NUM; i++)
    {
        float sign = (i == 0) ? WHEEL_DIR_SIGN_LEFT : WHEEL_DIR_SIGN_RIGHT;
        if (wheels[i] != 0)
        {
            float wt = wheel_with_low_speed_damp(i, wheels[i],
                                                 wheel_torque[i]);
            DJIMotorSetTorque(wheels[i], wt * sign);
        }
    }
    return 0;
}

int OutputMap_Apply(const JointState_t *joints, const LegLengthCtrl_t *leg_ctrl,
                    const ChassisVirtualInput_t *u, DJIMotorInstance *wheels[CHASSIS_WHEEL_NUM],
                    DMMotorInstance *legs[4], uint8_t enable)
{
    return output_apply(joints, leg_ctrl, u, wheels, legs, enable, 0U);
}

int OutputMap_ApplyRotary(const JointState_t *joints, const LegLengthCtrl_t *leg_ctrl,
                          const ChassisVirtualInput_t *u, DJIMotorInstance *wheels[CHASSIS_WHEEL_NUM],
                          DMMotorInstance *legs[4], uint8_t enable)
{
    return output_apply(joints, leg_ctrl, u, wheels, legs, enable, 1U);
}
