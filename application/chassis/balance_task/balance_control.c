/**
 * @file balance_control.c
 * @brief 十维 LQR 实现
 */
#include "balance_control.h"
#include "leg_kinematics.h"
#include <math.h>
#include <string.h>

/* LQR 反馈增益缩放: 1.0=模型原始 K
 * 轮子行 0/1 与腿矩行 2/3 分开缩放, 避免腿太猛 */
#ifndef LQR_GAIN_SCALE_WHEEL
#define LQR_GAIN_SCALE_WHEEL 1.0f   /* 与 sim_balance.py 的 sc=[1,1,1,1] 一致 */
#endif
#ifndef LQR_GAIN_SCALE_LEG
#define LQR_GAIN_SCALE_LEG 1.0f     /* 辨识已 valid 9/9 且仿真平衡, 不再缩腿 */
#endif
/* 轮子行的腿摆角通道权重缩放。
 * 依据上一版控制律的量级: 起身阶段腿对轮子的前馈 -R·F·sinθ, F≈75N,
 * R=0.0735 -> 等效摆角增益 ≈ 5.5 N·m/rad; K 表该通道为 9.9 N·m/rad。
 * 取 0.55 -> 9.9*0.55≈5.4, 与验证过的控制律同量级。 */
#ifndef LQR_WHEEL_SWING_SCALE
#define LQR_WHEEL_SWING_SCALE 0.55f
#endif
/* 轮子行的位置/速度通道缩放: 实车 LQR 一直往前跑, 主因是速度列
 * (K[0][1]≈-5.9 -> u=+5.9*s_dot, s_dot 顶钳位时给满 3N·m 持续加速)
 * 和位置列 (K[0][0]≈-2.5, 车越往前推得越狠)。姿态本身靠俯仰列,
 * 缩这两列只影响"追位置"的激进程度。 */
#ifndef LQR_WHEEL_POS_SCALE
#define LQR_WHEEL_POS_SCALE 0.5f
#endif
#ifndef LQR_WHEEL_VEL_SCALE
#define LQR_WHEEL_VEL_SCALE 0.3f
#endif

/* K/u_d 调度的腿长下限: 低腿长区辨识平衡解退化, 用该腿长的增益 */
#ifndef LQR_SCHED_MIN
#define LQR_SCHED_MIN 0.176f
#endif

/* ---- 稳态积分 (只在接近稳态时接入) ----
 * LQR 没有积分作用, 平衡点/前馈的微小残差会变成固定的俯仰偏置和速度漂移。
 * 接入条件按"姿态是否收敛"判断 (角速度小、腿摆接近参考), 不要求速度小——
 * 速度漂移正是要靠积分消掉的东西。条件持续 0.3 s 才接入; 姿态发散就退出清零。 */
#ifndef LQR_INT_ENGAGE_THBD
#define LQR_INT_ENGAGE_THBD 0.30f   /* rad/s 俯仰角速度 */
#endif
#ifndef LQR_INT_ENGAGE_SWD
#define LQR_INT_ENGAGE_SWD 0.50f    /* rad/s 腿摆角速度 */
#endif
#ifndef LQR_INT_ENGAGE_SW
#define LQR_INT_ENGAGE_SW 0.40f     /* rad 腿摆误差 (允许稳态偏置, 否则积分永远接不上) */
#endif
#ifndef LQR_INT_RELEASE_THBD
#define LQR_INT_RELEASE_THBD 0.60f
#endif
#ifndef LQR_INT_RELEASE_SWD
#define LQR_INT_RELEASE_SWD 1.00f
#endif
#ifndef LQR_INT_RELEASE_SW
#define LQR_INT_RELEASE_SW 0.70f
#endif
#ifndef LQR_INT_HOLD_TICKS
#define LQR_INT_HOLD_TICKS 100U
#endif
#ifndef LQR_INT_LIMIT
#define LQR_INT_LIMIT 2.0f
#endif
#ifndef LQR_INT_GAIN_SD
#define LQR_INT_GAIN_SD 2.0f
#endif
#ifndef LQR_INT_GAIN_THB
#define LQR_INT_GAIN_THB 20.0f
#endif
#define LQR_INT_DT 0.001f

/* 误差钳位: [s, s_dot, phi, phi_dot, th_l, th_l_dot, th_r, th_r_dot, th_b, th_b_dot] */
static const float error_clamp[10] = {
    0.50f, 1.00f, 0.50f, 1.00f,
    0.50f, 2.00f, 0.50f, 2.00f,
    0.50f, 2.00f
};

static float wrap_pi(float angle)
{
    while (angle > 3.14159265f)
        angle -= 6.28318531f;
    while (angle < -3.14159265f)
        angle += 6.28318531f;
    return angle;
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void BalanceControl_Init(BalanceControl_t *bc)
{
    if (bc != 0)
        memset(bc, 0, sizeof(*bc));
}

/* 简单显式负反馈平衡控制 (符号明确, 不依赖辨识 K 表)。
 * 轮矩:   τ = -(Kp·θ_b + Kd·θ̇_b + Kv·s_dot + Kpp·(s-s_ref))
 * 腿摆矩: M = -(Kps·θ_w + Kd_s·θ̇_w),  θ_w = θ_leg - θ_b (世界系角)
 * 仿真验证 (L=0.19, 初始俯仰 4.6°): pitch 稳到 +1.6°, 车速 −0.036m/s。 */
#ifndef CHASSIS_SIMPLE_BALANCE
#define CHASSIS_SIMPLE_BALANCE 0   /* 用辨识 K 表(配平姿态参考) */
#endif
#ifndef SIMPLE_KP_PITCH
#define SIMPLE_KP_PITCH 80.0f
#endif
#ifndef SIMPLE_KD_PITCH
#define SIMPLE_KD_PITCH 6.0f
#endif
#ifndef SIMPLE_KV
#define SIMPLE_KV 40.0f
#endif
#ifndef SIMPLE_KP_POS
#define SIMPLE_KP_POS 5.0f
#endif
#ifndef SIMPLE_KP_SWING
#define SIMPLE_KP_SWING 60.0f
#endif
#ifndef SIMPLE_KD_SWING
#define SIMPLE_KD_SWING 2.0f
#endif

int BalanceControl_Update(BalanceControl_t *bc, const ChassisState_t *state,
                          const ChassisRef_t *ref, const float leg_len[2],
                          ChassisVirtualInput_t *out)
{
    const ChassisModel_t *model;
    /* 1kHz 热路径: 三个 10 维临时数组放静态区, 避免每拍在任务栈上
     * 分配/初始化 120 字节。本函数只在 ChassisTask 单线程调用, 无重入。 */
    static float x[10], xr[10], err[10];
    int i, j;

    if (bc == 0 || state == 0 || ref == 0 || leg_len == 0 || out == 0)
        return -1;

#if CHASSIS_SIMPLE_BALANCE
    (void)leg_len;
    {
        float thb = state->theta_b;
        float thbd = state->theta_b_dot;
        float ep = state->s - ref->position_ref;
        float tw = -(SIMPLE_KP_PITCH * thb + SIMPLE_KD_PITCH * thbd
                     + SIMPLE_KV * state->s_dot + SIMPLE_KP_POS * ep);
        if (tw > 3.0f) tw = 3.0f;
        if (tw < -3.0f) tw = -3.0f;
        out->wheel_torque[0] = tw;
        out->wheel_torque[1] = tw;
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            float thw = state->theta_l[i] - thb;
            float thwd = state->theta_l_dot[i] - thbd;
            float m = -(SIMPLE_KP_SWING * thw + SIMPLE_KD_SWING * thwd);
            if (m > 12.0f) m = 12.0f;
            if (m < -12.0f) m = -12.0f;
            out->leg_torque[i] = m;
        }
    }
    bc->valid = 1U;
    return 0;
#else

    /* 腿长超出拟合范围时按边界长度调度 LQR, 保证超界仍输出恢复力矩 */
    {
        float l0 = leg_len[0];
        float l1 = leg_len[1];
        if (l0 < LEG_KIN_LEN_MIN) l0 = LEG_KIN_LEN_MIN;
        if (l0 > LEG_KIN_LEN_MAX) l0 = LEG_KIN_LEN_MAX;
        if (l1 < LEG_KIN_LEN_MIN) l1 = LEG_KIN_LEN_MIN;
        if (l1 > LEG_KIN_LEN_MAX) l1 = LEG_KIN_LEN_MAX;
        if (ChassisModel_Update(l0, l1) != 0)
        {
            bc->valid = 0U;
            memset(out, 0, sizeof(*out));
            return -1;
        }
    }
    model = ChassisModel_Get();
    if (model == 0 || !model->valid)
    {
        bc->valid = 0U;
        memset(out, 0, sizeof(*out));
        return -1;
    }
    {
        float l0 = leg_len[0];
        float l1 = leg_len[1];
        int r, c;
        if (l0 < LEG_KIN_LEN_MIN) l0 = LEG_KIN_LEN_MIN;
        if (l0 > LEG_KIN_LEN_MAX) l0 = LEG_KIN_LEN_MAX;
        if (l1 < LEG_KIN_LEN_MIN) l1 = LEG_KIN_LEN_MIN;
        if (l1 > LEG_KIN_LEN_MAX) l1 = LEG_KIN_LEN_MAX;
        /* 低腿长区 (125~151mm) 辨识出的平衡解是退化的 (腿力只有 8N, 撑不住
         * 车体), 那两格的增益不可靠, 实测会在抬腿时激励 ±14° 的腿摆振荡。
         * 低于 LQR_SCHED_MIN 时统一用 0.176m 那格的 K/u_d —— K 随腿长变化很缓,
         * 而腿长环仍按真实腿长工作。 */
        {
            float s0 = l0, s1 = l1;
            if (s0 < LQR_SCHED_MIN) s0 = LQR_SCHED_MIN;
            if (s1 < LQR_SCHED_MIN) s1 = LQR_SCHED_MIN;
            LQRGain_Get(s0, s1, bc->K);
            /* 当前 LQRUd_Get() 读取 model_generated.c 的解析模型表。
             * 实车辨识表尚未接入；该前馈未经实车验证，不应据此进行平衡测试。 */
            LQRUd_Get(s0, s1, bc->u_d);
        }
        /* 反馈增益缩放: 轮子行 0/1 与腿矩行 2/3 分开, 腿矩更保守。
         * 仿真轮子执行器符号已修正(MJCF gear=-1, +轮矩=前进+抬头, 与实车一致),
         * 所以这里直接使用 K 表, 不再对俯仰列取反。 */
        for (r = 0; r < 4; r++)
        {
            float s = (r < 2) ? LQR_GAIN_SCALE_WHEEL : LQR_GAIN_SCALE_LEG;
            for (c = 0; c < 10; c++)
                bc->K[r][c] *= s;
        }
        /* 轮子行的腿摆角通道 (col 4-7) 权重缩小: K 表该通道增益很大
         * (K[0][4]≈-9.9), 腿摆 ±0.18rad 就给轮子 ~1.8N·m 前进轮矩, 实测
         * 车被推着一路跑到 3.3m/s 翻车。保留耦合但降低权重。 */
        for (r = 0; r < 2; r++)
            for (c = 4; c < 8; c++)
                bc->K[r][c] *= LQR_WHEEL_SWING_SCALE;
        /* 轮子行位置/速度通道缩放 (见上面宏定义) */
        for (r = 0; r < 2; r++)
        {
            bc->K[r][0] *= LQR_WHEEL_POS_SCALE;
            bc->K[r][1] *= LQR_WHEEL_VEL_SCALE;
        }
    }

    x[0] = state->s;
    x[1] = state->s_dot;
    x[2] = state->phi;
    x[3] = state->phi_dot;
    x[4] = state->theta_l[0];
    x[5] = state->theta_l_dot[0];
    x[6] = state->theta_l[1];
    x[7] = state->theta_l_dot[1];
    x[8] = state->theta_b;
    x[9] = state->theta_b_dot;

    xr[0] = ref->position_ref;
    xr[1] = ref->speed_ref;
    xr[2] = ref->yaw_ref;
    xr[3] = ref->yaw_rate_ref;
    xr[4] = ref->leg_swing[0];
    xr[5] = ref->leg_swing_dot[0];
    xr[6] = ref->leg_swing[1];
    xr[7] = ref->leg_swing_dot[1];
    xr[8] = ref->pitch;
    xr[9] = ref->pitch_dot;

    for (i = 0; i < 10; i++)
    {
        float e = x[i] - xr[i];
        if (i == 2)
            e = wrap_pi(e);
        e = clampf(e, -error_clamp[i], error_clamp[i]);
        if ((ref->gain_mask & (1U << i)) == 0U)
            e = 0.0f;
        err[i] = e;
        bc->x_err[i] = e;
    }

    /* 稳态积分: 迟滞 + 保持计数, 差不多稳定了才接入 */
    {
        float esd = err[1];
        float eth = err[8];
        float thbd = fabsf(err[9]);
        float swd = fmaxf(fabsf(err[5]), fabsf(err[7]));
        float sw = fmaxf(fabsf(err[4]), fabsf(err[6]));
        if (bc->int_on)
        {
            if (thbd > LQR_INT_RELEASE_THBD ||
                swd > LQR_INT_RELEASE_SWD ||
                sw > LQR_INT_RELEASE_SW)
            {
                bc->int_on = 0U;
                bc->int_hold = 0U;
                bc->i_sd = 0.0f;
                bc->i_thb = 0.0f;
            }
        }
        else
        {
            if (thbd < LQR_INT_ENGAGE_THBD &&
                swd < LQR_INT_ENGAGE_SWD &&
                sw < LQR_INT_ENGAGE_SW)
            {
                if (bc->int_hold < LQR_INT_HOLD_TICKS)
                    bc->int_hold++;
                if (bc->int_hold >= LQR_INT_HOLD_TICKS)
                    bc->int_on = 1U;
            }
            else
            {
                bc->int_hold = 0U;
            }
        }
        if (bc->int_on)
        {
            bc->i_sd = clampf(bc->i_sd + esd * LQR_INT_DT,
                              -LQR_INT_LIMIT, LQR_INT_LIMIT);
            bc->i_thb = clampf(bc->i_thb + eth * LQR_INT_DT,
                               -LQR_INT_LIMIT, LQR_INT_LIMIT);
        }
    }

    for (i = 0; i < 4; i++)
    {
        float sum = 0.0f;
        for (j = 0; j < 10; j++)
            sum += bc->K[i][j] * err[j];
        bc->u[i] = -sum + bc->u_d[i];
        /* 稳态积分: 与 sim_balance.py 保持一致 (u -= INT_GAIN * integral)。
         * 仿真闭环验证平衡, 说明这个方向是对的; 之前误改 += 是受轮矩取反误导,
         * 取反已回退, 积分也回退到 -=。 */
        if (i < 2)
            bc->u[i] -= LQR_INT_GAIN_SD * bc->i_sd;
        else
            bc->u[i] -= LQR_INT_GAIN_THB * bc->i_thb;
    }

    /* 输出限幅: 轮 ±3 N·m, 虚拟腿摆矩 ±12 N·m。
     * 轮矩上限收到 3 N·m: 6 N·m 接近 M3508 峰值, 实测有减速箱被顶伤/卡死;
     * 平衡需要的轮矩由 K 表现场算, 正常工况远低于 3 N·m, 只有发散时才会顶到。
     * 注意: 轮矩不取反。辨识 apply_ctrl 与 sim_balance.py 都是 u[0] -> 左轮、
     * u[1] -> 右轮 直连(物理镜像由 output_map 的 WHEEL_DIR_SIGN 处理), 且
     * 仿真闭环验证平衡。之前误加 -u 取反, 导致前倾轮子反向、正反馈跑飞, 已回退。 */
    out->wheel_torque[0] = clampf(bc->u[0], -3.0f, 3.0f);
    out->wheel_torque[1] = clampf(bc->u[1], -3.0f, 3.0f);
    out->leg_torque[0] = clampf(bc->u[2], -12.0f, 12.0f);
    out->leg_torque[1] = clampf(bc->u[3], -12.0f, 12.0f);

    bc->valid = 1U;
    return 0;
#endif /* CHASSIS_SIMPLE_BALANCE */
}
