/**
 * @file leg_length_ctrl.c
 * @brief 腿长 PID + 重力前馈
 *
 * 注意: PDF 里的 Kd 很大是因为其 PID 未乘控制周期; 本工程 PID 使用 dt,
 * 因此 Kd 需要按实际周期重新整定, 这里给的是 1 kHz 下的初始值。
 */
#include "leg_length_ctrl.h"
#include "leg_kinematics.h"
#include "model_generated.h"
#include <math.h>
#include <string.h>

#define LEG_F_MIN (-100.0f)
#define LEG_F_MAX (400.0f)
/* 重力前馈缩放: 理想支撑力是 W/cosθ (随摆角变化), 实测略偏大,
 * 取 0.9 让腿略微"软"一点, 避免顶过/和摆角耦合振荡。 */
#ifndef LEG_GRAVITY_FF_SCALE
#define LEG_GRAVITY_FF_SCALE 1.0f
#endif
/* 工作参考上限为 LEG_KIN_LEN_MAX (0.330 m)。越程 10 mm 后撤销向外力；
 * 旧 0.320 m 切力点位于工作区内，导致长腿配平时支撑力直接归零。
 * 参考仍钳在工作区内，伸展速度/过冲保护继续独立生效。 */
#define LEG_HARD_MAX (LEG_KIN_LEN_MAX + 0.010f)

/* ---- 快速保护 (速度级) ----
 * 顶飞是速度事件: 腿一旦开始快速外伸, 等位置越过 LEG_HARD_MAX 再限力已经
 * 来不及(实测 1s 内可冲 100mm+)。这里在力输出处直接按速度/超调切断向外的
 * 推力, 不依赖参考斜坡或前馈衰减。
 * 抬升需要约 80N/腿(整车 16.1kg), 推力上限留 1.5 倍余量。 */
#define LEG_EXT_RATE_MAX   (0.50f)  /* m/s, 超过后直接撤销向外力 */
#define LEG_EXT_RATE_HARD  (0.60f)  /* m/s, 超过后除撤力外还清位置 PID 积分 */
#define LEG_EXT_RATE_SOFT  (0.30f)  /* m/s, 预留阈值；当前逻辑未使用连续衰减 */
/* N, 单腿向外推力上限。折叠位(127mm)腿长力臂只有 0.11 m/rad, 220N 仅对应
 * 24 N·m, 而关节上限是 40 N·m; 放到 400N 让力矩用满, 由关节 40 N·m 限幅
 * 兜底。速度/超调/左右差保护仍在, 防止过死点后弹飞。 */
#define LEG_F_PUSH_MAX     (400.0f)
#define LEG_OVERSHOOT_CUT  (0.020f) /* m, 实测超参考 20mm 仍在外推则切断 */
/* 伸展速度环参数 (抬升阶段): 力 = 重力前馈 + Kp_v·速率误差 + 积分。
 * 积分自动把力涨到能破静摩擦/楔死为止, 比"突破推力+伸展助力"更平滑,
 * 也不会因为位置误差小而停住。
 * 实车震荡: 原 Kp=600 时腿的等效质量只有 1~2kg, 闭环带宽 ~50Hz, 而速率
 * 反馈是 40ms 低通 + DM 500Hz 力矩环 + CAN 延迟(~5ms), 相位裕度为负,
 * 腿一受力就高频极限环(实测力打满 -100N, 左腿冲过死点 421mm/-74°)。
 * 仿真能过是因为没有执行器延迟。按"穿越频率 ≪ 1/(滤波+延迟)"取
 * Kp=60 (带宽 ~30rad/s, 滞后 ~60°), 破静摩擦改由积分慢速完成。 */
#define LEG_VEL_KP         (60.0f)   /* N per (m/s), 原先 600 实车震荡 */
#define LEG_VEL_KI         (1000.0f) /* N per m, 积分负责破静摩擦 */
#define LEG_VEL_INT_MAX    (60.0f)   /* N, 速度环积分限幅 */

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void LegLengthCtrl_Init(LegLengthCtrl_t *ll)
{
    /* Kp 原为 2000, 是承重工况(腿顶车体 ~7kg/腿)整定的。起身阶段腿悬空
     * (~0.7kg), 同样的 Kp 使闭环带宽高出近 3 倍, 和 DM 力矩环的延时一起
     * 形成极限环振荡(实测力在 ±130N 之间乱跳, 腿伸不快还随时顶飞)。
     * 降到 800: 承重 1.3Hz / 悬空 4Hz, 都能稳住; 抬升力改由误差门控的重力
     * 前馈提供(见 chassis.c), 不依赖 P 项硬顶。 */
    PID_Init_Config_s cfg = {
        .Kp = 400.0f,
        .Ki = 20.0f,
        .Kd = 0.0f,
        .MaxOut = LEG_F_MAX,
        .MaxOut_ = LEG_F_MIN,
        .IntegralLimit = 50.0f,
        .DeadBand = 0.0005f,
        .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
    };
    int i;

    if (ll == 0)
        return;
    memset(ll, 0, sizeof(*ll));
    ll->gravity_scale = 0.0f;   /* 默认关: 由 chassis_gravity_ff_scale 显式打开 */
    ll->damp = 120.0f;          /* 默认按承重平衡整定; 起身阶段调用方改 40 */
    for (i = 0; i < CHASSIS_LEG_NUM; i++)
        PIDInit(&ll->pid[i], &cfg);
}

float LegLengthCtrl_Update(LegLengthCtrl_t *ll, int side,
                           const LegState_t *leg, float length_ref, float dt)
{
    float pid_out, gravity_ff, mass, force;

    if (ll == 0 || leg == 0 || side < 0 || side >= CHASSIS_LEG_NUM)
        return 0.0f;
    if (!isfinite(length_ref) || !isfinite(leg->length) || !isfinite(dt) ||
        dt <= 0.0f || dt > 0.05f)
        return 0.0f;

    /* 腿长参考限制在动力学拟合范围内, 但绝不允许把参考钳到"比实测更远":
     * 实测已低于 LEG_KIN_LEN_MIN 时, 若把参考钳到 MIN, 会产生几十毫米的
     * 固定误差, PID + 重力前馈一起把腿一路推到机械限位 (实测 130mm 的腿
     * 在 1s 内冲到 341mm)。已越界时只允许保持, 不再外推。 */
    {
        float lo = LEG_KIN_LEN_MIN;
        float hi = LEG_KIN_LEN_MAX;
        if (leg->length < lo) lo = leg->length;
        if (leg->length > hi) hi = leg->length;
        if (length_ref < lo) length_ref = lo;
        if (length_ref > hi) length_ref = hi;
    }

    /* 注意: 这里不再因 leg->valid==0 而放弃控制。
     * 腿长超出 0.100~0.330 时动力学拟合无效, 但正是要靠 PID 把腿拉回范围内,
     * 否则真机一旦越界就永久失去控制能力。 */
    pid_out = PIDCalculateWithDt(&ll->pid[side], leg->length, length_ref, dt);
    /* 通用 PID 在死区内返回 0，但仍保留 Iout。承重时该积分补偿前馈与
     * 实际支撑力的差值，进入死区后仍需输出，否则腿会离开目标再次积分。
     * 死区内停止积分和比例调节，保留已经学到的静态支撑补偿。 */
    if (fabsf(ll->pid[side].Err) <= ll->pid[side].DeadBand)
        pid_out = ll->pid[side].Iout;

    /* 重力前馈: 把机体重量分摊到两条腿。
     * 支撑力沿腿方向, 重力沿腿的分量取决于腿相对世界系的夹角。
     * 估计器约定: θ_b = -imu.pitch (模型抬头为正), 腿摆角正 = 腿向后摆,
     * 由机体->世界旋转可得腿在世界系的夹角
     *   θ_world = θ_leg + imu.pitch = θ_leg - θ_b
     * 只用机体系摆角, 车体俯仰时补偿相位就错了 (俯仰 8° 时 cos 误差约 1%,
     * 但更关键的是它与摆角耦合时的相位)。 */
    mass = 0.5f * MODEL_M_BODY + MODEL_M_LEG_L + MODEL_M_WHEEL;
    gravity_ff = LEG_GRAVITY_FF_SCALE * mass * 9.81f
                / fmaxf(cosf(leg->swing - ll->body_pitch), 0.5f);
    if (isfinite(ll->support_trim[side]) && ll->support_trim[side] > 0.0f)
        gravity_ff = ll->support_trim[side] /
            fmaxf(cosf(leg->swing - ll->body_pitch), 0.5f);

    /* 腿长阻尼 (滤波后): Kp=400 配 ~1.4kg 的腿, 固有频率 ~2.7Hz 且 Kd=0,
     * 保持阶段会以这个频率来回晃 (实测 135~174mm)。这里用 40ms 一阶低通
     * 滤掉编码器速度噪声后, 加 ~35 N·s/m 的阻尼 (zeta≈0.7)。
     * 滤波由 20ms 加到 40ms 是为了速度环: 实车执行器延迟下 20ms 不足以
     * 压住速率反馈噪声, 速度环会以滤波器截止频率附近高频震荡。 */
    if (isfinite(leg->length_dot))
    {
        float alpha = dt / (0.040f + dt);
        ll->len_rate_f[side] += (leg->length_dot - ll->len_rate_f[side]) * alpha;
    }
    /* 伸展速度环 (抬升阶段, vel_ref>0): 直接控伸展速率 30mm/s。
     * 速度误差积分把力自动涨到破静摩擦/楔死为止, 再随速率收敛退回去,
     * 比"突破推力+伸展助力"平滑, 也不会在离架点因位置误差小而停住。 */
    if (ll->vel_ref > 0.0f)
    {
        float v_err = ll->vel_ref - ll->len_rate_f[side];
        float integ = ll->vel_integ[side] + LEG_VEL_KI * v_err * dt;
        if (integ > LEG_VEL_INT_MAX) integ = LEG_VEL_INT_MAX;
        if (integ < -LEG_VEL_INT_MAX) integ = -LEG_VEL_INT_MAX;
        ll->vel_integ[side] = integ;
        force = clampf(ll->gravity_scale * gravity_ff
                       + LEG_VEL_KP * v_err + integ,
                       LEG_F_MIN, LEG_F_MAX);
    }
    else
    {
        /* 抬升伸展助力 (带 3mm 死区的软比例): 车体完全压到腿上后, 位置环
         * Kp*误差在 5~10mm 处只有 2~4N, 顶不过关节静摩擦/几何减速, 腿停在
         * 目标下面几毫米 (实测 162.7/167.3, 力 85N≈车重)。 */
        float assist = 0.0f;
        if (ll->extend_assist > 0.5f)
        {
            float e = length_ref - leg->length;
            if (isfinite(e) && e > 0.003f)
            {
                float a = (e - 0.003f) * (1.0f / 0.007f);
                if (a > 1.0f) a = 1.0f;
                assist = 22.0f * a;
            }
        }
        force = clampf(pid_out + ll->gravity_scale * gravity_ff + ll->breakaway
                       + assist - ll->damp * ll->len_rate_f[side],
                       LEG_F_MIN, LEG_F_MAX);
        ll->vel_integ[side] = 0.0f;
    }

    /* 工作区外的越程保护: 340 mm 后禁止向外推力，只允许收腿。
     * 该软件阈值不代表已经验证实车的机械限位；速度/过冲保护独立生效。 */
    if (leg->length > LEG_HARD_MAX && force > 0.0f)
        force = 0.0f;

    /* 速度级保护 (沿用 dbbe13e 基线): 外伸速率超过 0.50m/s 时直接撤销
     * 向外力，超过 0.60m/s 时同时清位置 PID 积分。0.30~0.50m/s 连续衰减
     * 尚未实现。 */
    if (force > 0.0f)
    {
        if (isfinite(leg->length_dot) && leg->length_dot > LEG_EXT_RATE_MAX)
        {
            force = 0.0f;
            if (leg->length_dot > LEG_EXT_RATE_HARD)
                PIDReset(&ll->pid[side]);
        }
        else if (leg->length - length_ref >
                 ((ll->extend_assist > 0.5f) ? 0.012f : LEG_OVERSHOOT_CUT))
        {
            /* 起身阶段超参考 12mm 就切断 (平时 20mm) */
            force = 0.0f;
            PIDReset(&ll->pid[side]);
        }
        else if (force > LEG_F_PUSH_MAX)
        {
            force = LEG_F_PUSH_MAX;
        }
    }

    ll->force[side] = force;
    return force;
}
