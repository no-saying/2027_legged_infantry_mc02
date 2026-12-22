/**
 * @file leg_length_ctrl.c
 * @brief 腿长 PID + 重力前馈
 *
 * 注意: PDF 里的 Kd 很大是因为其 PID 未乘控制周期; 本工程 PID 使用 dt,
 * 因此 Kd 需要按实际周期重新整定, 这里给的是 1 kHz 下的初始值。
 */
#include "leg_length_ctrl.h"
#include "leg_kinematics.h"
#include "leg_gravity_ff.h"
#include "gas_spring.h"
#include "model_generated.h"
#include <math.h>
#include <string.h>

#define LEG_F_MIN (-400.0f)
#define LEG_F_MAX (650.0f)
/* 平滑库仑摩擦前馈: 小误差时腿长 PID 只有 1~3N, 顶不过关节静摩擦,
 * 靠积分慢慢涨会先无响应再一下过冲. 这里在死区外按误差平滑注入
 * 伸/收两个方向的破静摩擦前馈, 到 2.5mm 满幅, 配合输出饱和回算积分. */
#define LEG_FRIC_FF_EXT_N   0.0f /* 稳定分支无此摩擦前馈; 关闭防 LQR 腿振荡 */
#define LEG_FRIC_FF_RET_N   0.0f
#define LEG_FRIC_FF_RAMP_M  0.0025f /* m, 从死区到满前馈的误差区间 */
#define LEG_INTEGRAL_LIMIT_N 80.0f /* N, 位置积分上限 (原 150N 容易冲过头) */
#define LEG_EXT_RATE_CAP 0.15f   /* m/s, 连续限速起点 */
#define LEG_EXT_RATE_KD 120.0f   /* N/(m/s), 超速率的连续附加阻尼 (原 2000 在悬空摆动时会激发 30Hz 极限环) */
/* 重力前馈缩放: 理想支撑力是 W/cosθ (随摆角变化), 实测略偏大,
 * 取 0.9 让腿略微"软"一点, 避免顶过/和摆角耦合振荡。 */
#ifndef LEG_GRAVITY_FF_SCALE
#define LEG_GRAVITY_FF_SCALE 1.0f
#endif
/* 工作参考上限为 LEG_KIN_LEN_MAX (0.340 m)。越程 10 mm 后撤销向外力；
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
 * 24 N·m, 而关节上限是 30 N·m (另给腿长环留余量由 OutputMap 分配);
 * 放到 400N 让力矩用满, 由关节 30 N·m 限幅兜底。速度/超调/左右差保护仍在,
 * 防止过死点后弹飞。 */
#define LEG_F_PUSH_MAX     (400.0f)
#define LEG_OVERSHOOT_CUT  (0.020f) /* m, 实测超参考 20mm 仍在外推则切断 */
/* 伸展速度环参数 (抬升阶段): 力 = 重力前馈 + Kp_v·速率误差 + 积分。
 * 积分自动把力涨到能破静摩擦/楔死为止, 比"突破推力+伸展助力"更平滑,
 * 也不会因为位置误差小而停住。
 * 实车震荡: 原 Kp=600 时腿的等效质量只有 1~2kg, 闭环带宽 ~50Hz, 而速率
 * 反馈是 40ms 低通 + DM 500Hz 力矩环 + CAN 延迟(~5ms), 相位裕度为负,
 * 腿一受力就高频极限环(实测力打满限幅, 左腿冲过死点 421mm/-74°)。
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
        .Kp = 800.0f,
        .Ki = 60.0f,
        .Kd = 0.0f,
        .MaxOut = LEG_F_MAX,
        .MaxOut_ = LEG_F_MIN,
        .IntegralLimit = LEG_INTEGRAL_LIMIT_N,
        .DeadBand = 0.0005f,
        .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
    };
    int i;

    if (ll == 0)
        return;
    memset(ll, 0, sizeof(*ll));
    ll->gravity_scale = 0.0f;   /* 默认关: 由 chassis_gravity_ff_scale 显式打开 */
    ll->gravity_ff_scale = 1.0f;
    ll->mass_scale = 1.0f;
    ll->output_scale = 1.0f;    /* 默认不缩放; DrawBack 起始软启动由调用方设 */
    ll->damp = 120.0f;          /* 默认按承重平衡整定; 起身阶段调用方改 40 */
    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        PIDInstance *p = &ll->pid[i];
        PIDInit(p, &cfg);
    }
}

void LegLengthCtrl_UpdateGas(LegLengthCtrl_t *ll, int side,
                             const LegState_t *leg, float body_pitch)
{
    GasSpring_t gs;
    if (ll == 0 || leg == 0 || side < 0 || side >= CHASSIS_LEG_NUM)
        return;
    GasSpring_Eval(leg->length, leg->swing - body_pitch, &gs);
    ll->gas_force[side] = gs.force_l;
    ll->gas_moment[side] = -gs.moment_theta;
    ll->dbg_gas_force[side] = gs.force_l;
#if GAS_SPRING_FRONT_TQ_ENABLE
    ll->gas_front_torque[side] = (side == LEG_SIDE_RIGHT)
        ? -GAS_SPRING_FRONT_TQ_R : GAS_SPRING_FRONT_TQ_L;
#else
    ll->gas_front_torque[side] = 0.0f;
#endif
}

float LegLengthCtrl_Update(LegLengthCtrl_t *ll, int side,
                           const LegState_t *leg, float length_ref, float dt)
{
    float pid_out, gravity_ff, mass, force, spring_ff = 0.0f;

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
     * 腿长超出 0.100~0.340 时动力学拟合无效, 但正是要靠 PID 把腿拉回范围内,
     * 否则真机一旦越界就永久失去控制能力。 */
    pid_out = PIDCalculateWithDt(&ll->pid[side], leg->length, length_ref, dt);
    /* 悬空/未承重阶段 (gravity_scale=0) 腿等效质量很小, Kp=800 配合 DM
     * 力矩环与 CAN 延迟会在收摆初期形成 ~15Hz 腿长极限环 (实测腿长
     * ±30mm、力 ±50N 抖). 随承重前馈爬升把位置环刚度从 25% 软化到 100%,
     * 承重后保持原 Kp 不变。 */
    {
        float load_scale = ll->gravity_scale;
        if (!isfinite(load_scale)) load_scale = 0.0f;
        if (load_scale < 0.0f) load_scale = 0.0f;
        if (load_scale > 1.0f) load_scale = 1.0f;
        pid_out *= 0.25f + 0.75f * load_scale;
    }
    /* 通用 PID 在死区内返回 0，但仍保留 Iout。承重时该积分补偿前馈与
     * 实际支撑力的差值，进入死区后仍需输出，否则腿会离开目标再次积分。
     * 死区内停止积分和比例调节，保留已经学到的静态支撑补偿。 */
    if (fabsf(ll->pid[side].Err) <= ll->pid[side].DeadBand)
        pid_out = ll->pid[side].Iout;

    /* 重力前馈: 由闭合五杆动力学导出的 (F_l, M_theta) 两个分量。
     * 估计器约定: θ_b = -imu.pitch (模型抬头为正), 腿摆角正 = 腿向后摆,
     * 世界系腿角 θ_world = θ_leg - θ_b。只用机体系摆角会在车体俯仰时
     * 把补偿相位算错。
     * 旧实现只用了 W/cosθ 的竖向力 (两力杆假设), 丢掉了腿自重项和
     * 地面反力摆矩; 详见 leg_gravity_ff.h 的推导。 */
    mass = 0.5f * MODEL_M_BODY + MODEL_M_LEG_L + MODEL_M_WHEEL;
    {
        float ms = ll->mass_scale;
        if (!isfinite(ms) || ms < 0.5f || ms > 1.5f) ms = 1.0f;
        mass *= ms;
    }
    {
        LegGravityFF_t gff;
        float th_world = leg->swing - ll->body_pitch;
        if (LegGravityFeedforward(leg->length, th_world, mass * 9.81f,
                                  &gff) == 0)
        {
            gravity_ff = LEG_GRAVITY_FF_SCALE * gff.force_l;
            ll->moment[side] = ll->gravity_scale * LEG_GRAVITY_FF_SCALE *
                               gff.moment_theta;
        }
        else
        {
            /* 几何非法时退回旧的竖向力近似, 摆矩给 0 (宁可少给不多给) */
            gravity_ff = LEG_GRAVITY_FF_SCALE * mass * 9.81f /
                         fmaxf(cosf(th_world), 0.5f);
            ll->moment[side] = 0.0f;
        }
        ll->dbg_moment[side] = ll->moment[side];
    }
    if (isfinite(ll->support_trim[side]) && ll->support_trim[side] > 0.0f)
        gravity_ff = ll->support_trim[side] /
            fmaxf(cosf(leg->swing - ll->body_pitch), 0.5f);
    {
        float ff_scale = isfinite(ll->gravity_ff_scale)
            ? ll->gravity_ff_scale : 1.0f;
        gravity_ff *= ff_scale;
    }

    /* 气弹簧 (左前/右前): 台架辨识的等效外撑力直接从执行器指令中扣掉。
     * 弹簧是物理件, 不受 gravity_scale 门控 (悬空/台架测试时它也在),
     * 所以单独一项, 不乘 gravity_scale。表未标定 (ENABLE=0) 时恒 0。 */
    LegLengthCtrl_UpdateGas(ll, side, leg, ll->body_pitch);
    spring_ff = ll->gas_force[side];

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
        force = clampf(ll->gravity_scale * gravity_ff - spring_ff
                       + LEG_VEL_KP * v_err + integ,
                       LEG_F_MIN, LEG_F_MAX);
        ll->dbg_pid[side] = LEG_VEL_KP * v_err + integ;
        ll->dbg_ff[side] = ll->gravity_scale * gravity_ff;
        ll->dbg_brk[side] = ll->dbg_assist[side] = ll->dbg_damp[side] = 0.0f;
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
            float assist_scale = ll->gravity_scale;
            if (!isfinite(assist_scale)) assist_scale = 0.0f;
            if (assist_scale < 0.0f) assist_scale = 0.0f;
            if (assist_scale > 1.0f) assist_scale = 1.0f;
            if (isfinite(e) && e > 0.003f)
            {
                /* 7mm 就满助力时等效刚度 ~4.6k N/m，和 PID/40ms 滤波
                 * 叠加易形成腿长极限环；放宽到 25mm 爬升、峰值 60N，
                 * 接近目标时软、需要抬升时推力足够。 */
                float a = (e - 0.003f) * (1.0f / 0.025f);
                /* 短腿折叠段助力从 60N 线性升到 180N (0.105→0.095m),
                 * 不用硬门限: 350N 的瞬间切换实测把腿打成 39Hz 极限环. */
                float amax = 60.0f;
                if (leg->length < 0.105f)
                {
                    float sc = (0.105f - leg->length) * (1.0f / 0.010f);
                    if (sc > 1.0f) sc = 1.0f;
                    if (sc < 0.0f) sc = 0.0f;
                    amax = 60.0f + 120.0f * sc;  /* 短腿段助力上限 180N, 300N 会粘滑弹跳 */
                }
                if (a > 1.0f) a = 1.0f;
                assist = amax * a * assist_scale;
            }
        }
        {
            /* 伸展速度硬限幅: 无论前馈/助力多大, 腿伸得比 0.15m/s 快
             * 就额外加大阻尼, 防止"收太短+摆多"时把车弹出去. */
            float over_rate = ll->len_rate_f[side] - LEG_EXT_RATE_CAP;
            float rate_brake = (over_rate > 0.0f) ? LEG_EXT_RATE_KD * over_rate : 0.0f;
            if (rate_brake > 80.0f) rate_brake = 80.0f;
            /* 双向平滑摩擦前馈: 伸腿和收腿都要有, 不在小误差时干等积分. */
            float fric_ff = 0.0f;
            {
                float e_pos = length_ref - leg->length;
                if (isfinite(e_pos))
                {
                    float ae = fabsf(e_pos);
                    float db = ll->pid[side].DeadBand;
                    if (ae > db)
                    {
                        float w = (ae - db) / LEG_FRIC_FF_RAMP_M;
                        if (w > 1.0f) w = 1.0f;
                        w = w * w * (3.0f - 2.0f * w);
                        fric_ff = (e_pos > 0.0f ? LEG_FRIC_FF_EXT_N : -LEG_FRIC_FF_RET_N) * w;
                    }
                }
            }
            {
                float raw = pid_out + ll->gravity_scale * gravity_ff - spring_ff
                            + ll->breakaway + assist + fric_ff
                            - ll->damp * ll->len_rate_f[side] - rate_brake;
                force = clampf(raw, LEG_F_MIN, LEG_F_MAX);
                /* 输出饱和回算积分 (anti-windup): 饱和时不再让 Iout 继续积. */
                if (raw > LEG_F_MAX && pid_out > 0.0f)
                {
                    ll->pid[side].Iout -= (raw - LEG_F_MAX);
                    if (ll->pid[side].Iout < -LEG_INTEGRAL_LIMIT_N)
                        ll->pid[side].Iout = -LEG_INTEGRAL_LIMIT_N;
                }
                else if (raw < LEG_F_MIN && pid_out < 0.0f)
                {
                    ll->pid[side].Iout += (LEG_F_MIN - raw);
                    if (ll->pid[side].Iout > LEG_INTEGRAL_LIMIT_N)
                        ll->pid[side].Iout = LEG_INTEGRAL_LIMIT_N;
                }
            }
        }
        ll->dbg_pid[side] = pid_out;
        ll->dbg_ff[side] = ll->gravity_scale * gravity_ff;
        ll->dbg_brk[side] = ll->breakaway;
        ll->dbg_assist[side] = assist;
        ll->dbg_damp[side] = -ll->damp * ll->len_rate_f[side];
        ll->vel_integ[side] = 0.0f;
    }

    /* 工作区外的越程保护: 340 mm 后禁止向外推力，只允许收腿。
     * 该软件阈值不代表已经验证实车的机械限位；速度/过冲保护独立生效。 */
    ll->dbg_force[side] = force;
    if (leg->length > LEG_HARD_MAX && force > 0.0f)
        force = 0.0f;

    /* 速度级保护 (沿用 dbbe13e 基线): 外伸速率超过 0.50m/s 时直接撤销
     * 向外力，超过 0.60m/s 时同时清位置 PID 积分。0.30~0.50m/s 连续衰减
     * 尚未实现。 */
    if (force > 0.0f)
    {
        if (isfinite(ll->len_rate_f[side]) && ll->len_rate_f[side] > LEG_EXT_RATE_MAX)
        {
            force = 0.0f;
            if (ll->len_rate_f[side] > LEG_EXT_RATE_HARD)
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

    ll->force[side] = force * ll->output_scale;
    return ll->force[side];
}
