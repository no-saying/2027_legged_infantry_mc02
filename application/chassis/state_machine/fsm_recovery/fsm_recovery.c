/**
 * @file fsm_recovery.c
 * @brief Recovery 子状态机 (文档 13.6) — 干净重写
 *
 *   Init -> TurnOver -> YawFront -> Swing -> DrawBack -> Return
 *
 * - Init (式121): 腿长参考设 l_max; 原始竖加速度 a_z>0.4g 说明机体已经翻过来
 *   朝上躺好, 直接 YawFront; 否则 TurnOver 主动翻身。
 * - TurnOver (式122): 两腿共用一个虚拟角参考, 目标 = 实测平均角 + 固定偏移
 *   (关节位置环, 每拍重设, 不做多圈累加)。卡死: 任一腿 |α̇|<35°/s 连续
 *   600 ms -> 反向。退出: a_z>0.4g 且两腿同边, 惩罚计数 >=100 -> YawFront。
 * - YawFront: 底盘板没有云台执行器, 只保持姿态。
 * - Swing:    两腿伸到 l_max 并后摆到 80° 起立预备角; 单腿卡死(S1)后
 *             先进 BackToVertical 收腿摆到垂直, 再 ToFinal 转到目标角。
 * - DrawBack (式125): 摆角 200°/s 到 0, 腿长 1.2 m/s 到交接高度 (150 mm);
 *   l_min 在本平台取交接高度, 再叠加承重准入后 Return。
 * - Return:   复位估计/参考, 启动 LQR 交接。
 *
 * 控制通路: 恢复段用关节位置环 (目标关节角 = 逆解(腿长,虚拟角), PD 输出
 * 关节力矩); LQR 仍使用虚拟力/矩 + 雅可比通路, 由 chassis.c 按模式分派。
 */
#include "fsm_recovery.h"
#include "model_generated.h"
#include "leg_kinematics.h"
#include "work_mode.h"
#ifndef HOST_SIM
#include "bsp_dwt.h"
#endif
#include <math.h>
#include <string.h>

/* ---- 姿态判定 ---- */
#define REC_FALL_UPRIGHT          0.80f
#define REC_FALL_UPRIGHT_PITCH    0.45f
#define REC_FALL_UPRIGHT_ROLL     0.30f
#define REC_FALL_UPRIGHT_SPEED    0.25f   /* m/s */
#define REC_FALL_UPRIGHT_RATE     0.70f   /* rad/s */

/* ---- TurnOver ---- */
#define REC_FALL_TURN_OFFSET      0.50f   /* 目标相对实测虚拟角的超前量 rad */
#define REC_FALL_STUCK_RATE       (35.0f * 0.017453292519943295f)
#define REC_FALL_STUCK_TIME       0.60f
#define REC_FALL_OVER_TICKS       100U    /* 式122 */
#define REC_FALL_YAW_ALIGN_TIMEOUT 1.5f   /* YawFront: 等云台对齐/无云台兜底超时 */

/* ---- Swing (文档 13.6 / 式123-124) ---- */
#define REC_SWING_ANGLE          (80.0f * 0.017453292519943295f) /* 起立预备角: 两腿向后摆 80° */
#define REC_SWING_TWO_PI         6.28318530717958647692f
#define REC_SWING_PI             3.14159265358979323846f
#define REC_SWING_RATE           (60.0f * 0.017453292519943295f) /* 参考摆角速率 60°/s */
#define REC_SWING_LEN_RATE       1.80f   /* 腿长参考速率 1.8 m/s */
#define REC_SWING_STUCK_RATE     (15.0f * 0.017453292519943295f) /* 卡死判据 |θdot|<15°/s */
#define REC_SWING_STUCK_ERR      (10.0f * 0.017453292519943295f) /* 卡死判据 |θ-θswing|>10° */
/* 退出: 两腿各自在 80°±15° 内; 同时保留左右腿偏差门 <15°,
 * 防止一条腿已到位另一条还留在前面. */
#define REC_SWING_ARRIVE_ERR     (15.0f * 0.017453292519943295f) /* 相对目标允许误差 ±15° */
#define REC_SWING_SYNC_ERR       (15.0f * 0.017453292519943295f) /* 左右腿摆角偏差 <15° */
#define REC_SWING_VERTICAL_ERR   (10.0f * 0.017453292519943295f) /* BackToVertical 到位判据 */
#define REC_SWING_MIN_LEN        0.110f  /* 脱困收腿到 110mm */
#define REC_SWING_STUCK_TIME     0.60f   /* 连续卡死 600ms */
#define REC_SWING_PITCH_MAX      0.80f   /* 退出姿态门: |pitch| < 0.80 rad + 余量 */
#define REC_SWING_ROLL_MAX       0.60f   /* 退出姿态门: |roll|  < 0.60 rad + 余量 */
#define REC_SWING_EXIT_ANGLE     (85.0f * 0.017453292519943295f) /* 摆到 |swing|<85° 即可卸力交 DrawBack */
#define REC_SWING_JOINT_KP       28.0f   /* Swing 只摆腿不承重; 2026-12-23 20→28 提高摆腿/锁腿刚度 */
#define REC_SWING_JOINT_KD       2.0f    /* 2026-12-23 1.5→2.0 配套阻尼 */
/* 1=Swing 阶段(两腿伸到 l_max 并向后摆预备角).
 * 实车反馈一开始摆腿时关节环振荡噪声大(旧版无 Swing 在 DrawBack 初始
 * 摆腿也存在); Swing 摆到 |swing|<85° 即卸力并交 DrawBack, 不再顶到 80°. */
#ifndef REC_FALL_SWING_ENABLE
#define REC_FALL_SWING_ENABLE 1
#endif

/* ---- 关节位置环 ---- */
#define REC_JOINT_KP              48.0f   /* N·m/rad, 2026-12-23 40→48 */
#define REC_JOINT_KI              24.0f   /* N·m/(rad·s), 2026-12-23 20→24 */
#define REC_JOINT_I_MAX           0.25f   /* rad·s, 积分限幅 */
#define REC_JOINT_I_ERR           0.08f   /* rad, 只在接近目标时积分 (反饱和) */
#define REC_JOINT_KD              3.6f    /* N·m·s/rad, 2026-12-23 3.0→3.6 */
#define REC_JOINT_TMAX            30.0f   /* N·m, 与 OutputMap 关节限幅一致 */

/* ---- DrawBack ---- */
#define REC_DRAW_SWING_RATE       (60.0f * 0.017453292519943295f) /* rad/s, 降速减小齿轮冲击噪声 */
/* 摆腿优先门: 摆角大时完全不管腿长, 让车重自然压腿, 所有关节力矩给摆角;
 * 摆到接近竖直 (~20°开始, ~8.6°全开) 再缓慢接回腿长环主动收腿。 */
#define REC_DRAW_FOLD_START       0.35f  /* rad (~20°) */
#define REC_DRAW_FOLD_FULL        0.15f  /* rad (~8.6°) */
#define REC_DRAW_LEN_RATE         0.80f
#define REC_DRAW_KICK_ANGLE       0.0349f /* -2°: 大俯仰段的摆角目标 (原来 0.20rad=-11.5°, 腿推不到) */
#define REC_DRAW_SWING_KP         80.0f  /* N·m/rad, 降增益避免摆腿高频极限环 */
#define REC_DRAW_SWING_KD         4.0f   /* N·m·s/rad */
#define REC_DRAW_STAND_SWING     (-0.0349f) /* -2°: 最终姿态略向前压, 增加轮地接触 */
#define REC_DRAW_SWING_M_MAX      24.0f  /* N·m, 限扭减小摆角冲击声 */
#define REC_DRAW_FF_RATE          2.0f   /* 重力前馈 0->1 的爬升率 /s */
#ifndef RECOVERY_HOLD_AT_STAND
#define RECOVERY_HOLD_AT_STAND    0
#endif
#define REC_DRAW_ROLL_OFF_MAX     0.003f /* 横滚差动腿长偏置限幅 m: 车身落地时防饱和不对称 */
#define REC_DRAW_LEN_FLOOR        0.115f /* 摆角大时的机械下限 */
#define REC_DRAW_LEN_FLOOR_SMALL  0.100f /* 摆角在 ±10° 内允许到 100mm */
#define REC_DRAW_SMALL_SWING      0.2617994f /* 15°: 摆角在此内才允许腿长到 100mm */
#define REC_DRAW_FINAL_LEN        0.100f  /* 摆角 ±10° 内允许收到 100mm */
#define REC_DRAW_FINAL_LEN_TOL    0.020f  /* 110mm 稳定容差 */
#define REC_DRAW_FF_START_LEN     0.160f /* 低于此腿长开始按长度进度介入 */
#define REC_DRAW_FF_ANG_START     0.80f   /* ~45.8°, 超过它前馈=0 */
#define REC_DRAW_FF_ANG_FULL      0.55f   /* ~31.5°, 低于它满前馈 (车体倾斜 20° 时腿仍能撑起) */
#define REC_DRAW_SHORT_LEN        0.130f  /* 不再收短: 保持交接高度 130mm, 腿要撑住车体 */
#define REC_DRAW_LEN_TOL          0.05f
#define REC_DRAW_LEN_DIFF         0.04f
#define REC_DRAW_ANGLE            0.20f      /* ~11.5° 交接摆角门 */
#define REC_DRAW_PITCH            0.50f      /* 28.6°: 实车动作到 ~20-24° 即交接, 靠 LQR 缓起接管 */
#define REC_DRAW_PITCH_RATE       0.15f      /* rad/s: 必须等收腿/摆腿稳定后再交接 */
#define REC_DRAW_ROLL             0.3490659f  /* 20° */
#define REC_DRAW_WHEEL_TORQUE     0.00f
#define REC_DRAW_WHEEL_PITCH_KP2  80.0f
#define REC_DRAW_WHEEL_PITCH_KD2  6.0f
#define REC_DRAW_WHEEL_MAX2       3.0f  /* 保持 3Nm */
#define REC_DRAW_WHEEL_SPEED_KV   40.0f
#define REC_DRAW_WHEEL_PITCH_KP   0.0f
#define REC_DRAW_WHEEL_PITCH_KD   0.0f
#define REC_DRAW_WHEEL_MAX        0.0f

/* ---- 安全 ---- */
#define REC_TIMEOUT_MS            60000U
#define REC_BENCH_TIMEOUT_MS      30000U

static float rec_clamp(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* 关节位置环: 按每腿目标 (腿长, 虚拟角) 逆解, 输出 active 关节力矩。
 * active 顺序 [thigh_R, rocker_R, thigh_L, rocker_L]; leg[0]=左, leg[1]=右。 */
static void rec_joint_track(FsmRecovery_t *r, const ChassisEstimator_t *est,
                            const float len[CHASSIS_LEG_NUM],
                            const float sw[CHASSIS_LEG_NUM], float dt,
                            uint8_t use_integral, float kp, float kd,
                            uint8_t use_rotary)
{
    float q_set[4];
    int i, j;

    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
    {
        int f = (i == LEG_SIDE_RIGHT) ? 0 : 2;
        float front, rear;
        float l = rec_clamp(len[i], LEG_KIN_LEN_MIN, LEG_KIN_LEN_MAX);
        if (use_rotary)
        {
            /* Recovery 使用 LegKinematics_ForwardRotary: 前关节是整条腿的
             * 连续转动角 (swing 展开), 后关节决定腿长. 普通 Inverse 对
             * >±180° 的展开角不适用, 这里按旋转模型反解:
             *   1) 先求使 ForwardRotary(anchor, rear).length = l 的 rear
             *   2) 由 swing(front) = swing(0) + front 得 front */
            LegVirtual_t v;
            LegKinematics_Inverse((LegSide_e)i, l, 0.0f, &front, &rear);
            {
                int iter;
                for (iter = 0; iter < 5; ++iter)
                {
                    float e, d;
                    LegKinematics_ForwardRotary((LegSide_e)i, 0.0f, rear, &v);
                    e = l - v.length;
                    d = v.jacobian[0][1];
                    if (fabsf(e) < 1.0e-5f || fabsf(d) < 1.0e-7f)
                        break;
                    rear += rec_clamp(e / d, -0.3f, 0.3f);
                }
            }
            LegKinematics_ForwardRotary((LegSide_e)i, 0.0f, rear, &v);
            front = sw[i] - v.swing;
        }
        else
        {
            LegKinematics_Inverse((LegSide_e)i, l, sw[i], &front, &rear);
        }
        q_set[f] = front;
        q_set[f + 1] = rear;
    }
    for (j = 0; j < 4; ++j)
    {
        float err = remainderf(q_set[j] - est->joints.q_active[j], 6.28318531f);
        /* 承重下纯 P 环有稳态误差 (腿长短 2cm 顶不动), 加慢积分消除。
         * 翻身阶段不用积分: 腿顶地时积分饱和会把机体弹飞 (仿真实测
         * v>2 m/s 触发硬停)。 */
        /* 积分门控由调用方给: 参考斜坡阶段 (use_integral=0) 清零防过冲;
         * 斜坡到位后 (use_integral=1) 全量积分, 用来把被车重压短的腿
         * (实车目标140只到100) 顶回目标。 */
        if (use_integral)
            r->joint_integ[j] = rec_clamp(r->joint_integ[j] + err * dt,
                                          -REC_JOINT_I_MAX, REC_JOINT_I_MAX);
        else
            r->joint_integ[j] = 0.0f;
        /* D 项用 20ms 低通的关节速率: DM 反馈 500Hz, 1kHz 环里直接用
         * 原始速率会在两次相同值之间跳变, 实测 TurnOver 出现 42Hz 抖动. */
        {
            float alpha = dt / (0.020f + dt);
            r->joint_rate_f[j] +=
                (est->joints.q_rate_active[j] - r->joint_rate_f[j]) * alpha;
        }
        r->joint_tau[j] = rec_clamp(kp * err +
                                    REC_JOINT_KI * r->joint_integ[j] -
                                    kd * r->joint_rate_f[j],
                                    -REC_JOINT_TMAX, REC_JOINT_TMAX);
    }
    r->joint_tau_valid = 1U;
}

/* Return: 文档 13.6 的交接复位, 同拍把控制交回 MATURE/LQR */
static int rec_return(FsmRecovery_t *r, ChassisCtx_t *ctx)
{
    ChassisEstimator_t *est = r->io.estimator;
    StandupHandoverObservation *obs = r->io.observation;
    float avg_len = 0.5f * (est->joints.leg[0].length +
                            est->joints.leg[1].length);
    /* 台架交接的 startup 是"上一拍的执行器输出"。
     * 地面 DrawBack 走虚拟力路径时, 恢复段的摆矩 (常为 -12~-14 N·m)
     * 与 LQR 配平前馈 (-6 N·m) 不同, 且估计器 moment_theta 含额外
     * 地面反力项; 若原样带入 50 ms 启动混合, LQR 腿矩会立即打满 -12
     * 把腿压塌 (2026-12-16 实测腿长 101->93mm、右摆角冲到 40°).
     * 地面恢复交接不再继承恢复段腿矩, 由 Blend 从 0 平滑升到 LQR 输出;
     * 旧台架布局仍保留估计器虚拟腿矩以保持连续性。 */
#if CHASSIS_RECOVERY_FALL_SEQ
    float startup[4] = {ctx->input.wheel_torque[0], ctx->input.wheel_torque[1],
                        0.0f, 0.0f};
#else
    float startup[4] = {ctx->input.wheel_torque[0], ctx->input.wheel_torque[1],
                        est->joints.leg[0].moment_theta,
                        est->joints.leg[1].moment_theta};
#endif
    int i;

    ChassisEstimator_RecoveryReturn(est, ctx);
    r->io.leg_ctrl->output_scale = 1.0f;
    obs->speed = ctx->state.s_dot;
    BalanceControl_SetIntegralEnabled(r->io.balance, 0U);
    BalanceControl_SetLesoEnabled(r->io.balance, 0U);
    WorkMode_ResetDepart(ctx);
    ctx->ref.pitch = ctx->state.theta_b;
    ctx->ref.pitch_dot = 0.0f;
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
    {
        ctx->ref.leg_len[i] = avg_len;
        ctx->ref.leg_len_dot[i] = 0.0f;
        ctx->ref.leg_swing[i] = est->joints.leg[i].swing;
        ctx->ref.leg_swing_dot[i] = 0.0f;
        r->len_ref[i] = avg_len;
        r->fall_swing[i] = est->joints.leg[i].swing;
    }
    ctx->ref.gain_mask = 0x3FFU;
    StandupHandover_Start(r->io.handover, obs, startup);
    /* 交接高度目标 150mm: 交接斜坡把腿拉到足够高的腿长，使轮子真正触地承重, 给 LQR
     * 足够的控制权限; 不再用 avg_len 覆盖成 ~120mm。 */
    StandupHandover_SetHeightTarget(r->io.handover, RECOVERY_HANDOVER_LENGTH_M);
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
    {
        r->io.handover->height_ref[i] = avg_len * cosf(obs->swing[i]);
        r->io.handover->height_rate[i] = 0.0f;
    }
    r->time = r->phase_timer = 0.0f;
    r->stable_cnt = 0U;
    r->active = 0U;
    r->completed = 1U;
    r->phase = FSM_RECOVERY_DONE;
    r->output_valid = 1U;
    r->joint_tau_valid = 0U;
    return 1;
}

/* ---- 倒地恢复主步 ---- */
static int rec_fall_step(FsmRecovery_t *r, ChassisCtx_t *ctx,
                         const ChassisDetect_t *detect, float dt)
{
    const SensorRaw_t *raw = r->io.raw;
    const ChassisEstimator_t *est = r->io.estimator;
    LegLengthCtrl_t *lc = r->io.leg_ctrl;
    ChassisVirtualInput_t *out = &ctx->input;
    float roll, pitch, up, az;
    float len_tgt[CHASSIS_LEG_NUM], sw_tgt[CHASSIS_LEG_NUM];
    uint8_t upright_pose, upright_ready, same_side;
    int i;

    r->output_valid = 0U;
    r->joint_tau_valid = 0U;
    memset(out, 0, sizeof(*out));
    /* DrawBack 由 LegLengthCtrl 控腿长, 500Hz 更新时保持上一次的力;
     * 其它阶段每拍清零, 防止残留力。 */
    if (r->phase != FSM_RECOVERY_FALL_DRAW_BACK)
        lc->force[0] = lc->force[1] = 0.0f;

    if (!r->io.armed || !raw || !est || !lc || !r->io.hard_stop ||
        !r->io.handover || !r->io.observation || !r->io.balance)
        return 0;

    roll = raw->imu.roll;
    pitch = ctx->state.theta_b;
    az = raw->imu.accel_b[2];

    /* 恢复阶段速度保护输入: 轮速地速 + 限幅后的估计车速, 两者都做
     * 30ms 一阶低通。避免长腿/大摆角姿态下小腿运动学微分尖峰被
     * WheelOdometry 的 relative 项放大成假 s_dot, 把车误判超速硬停。 */
    {
        float vl = raw->wheel_omega[0] * WHEEL_DIR_SIGN_LEFT * MODEL_R_WHEEL;
        float vr = raw->wheel_omega[1] * WHEEL_DIR_SIGN_RIGHT * MODEL_R_WHEEL;
        float vw = 0.5f * (vl + vr);
        float vs = rec_clamp(ctx->state.s_dot, -5.0f, 5.0f);
        float alpha = dt / (0.030f + dt);
        if (isfinite(vw))
            r->guard_wheel_f += alpha * (vw - r->guard_wheel_f);
        else
            r->guard_wheel_f = 0.0f;
        if (isfinite(vs))
            r->guard_sdot_f += alpha * (vs - r->guard_sdot_f);
        else
            r->guard_sdot_f = 0.0f;
    }

    /* ---- 安全判据 (恢复期间 FaultDetect 关闭, 这里兜底) ---- */
    {
        uint8_t bad = 0U, reason = 0U;
        float w2 = raw->imu.gyro[0] * raw->imu.gyro[0] +
                   raw->imu.gyro[1] * raw->imu.gyro[1] +
                   raw->imu.gyro[2] * raw->imu.gyro[2];
        float v_limit = (r->phase == FSM_RECOVERY_FALL_TURN_OVER) ? 3.0f : 2.0f;
        if (!isfinite(roll) || !isfinite(pitch) || !isfinite(az) ||
            !isfinite(raw->imu.accel_b[2]) || !isfinite(ctx->state.s_dot))
        { bad = 1U; reason = 1U; }
        else if (fabsf(r->guard_sdot_f) > v_limit ||
                 fabsf(r->guard_wheel_f) > v_limit)
        { bad = 1U; reason = 2U; }
        else if (!isfinite(w2) ||
                 w2 > ((r->phase == FSM_RECOVERY_FALL_TURN_OVER)
                           ? 1600.0f : 157.9137f)) /* 翻身允许 ~40rad/s */
        { bad = 1U; reason = 3U; }
        if (!bad)
            for (i = 0; i < 4; ++i)
                if (!isfinite(est->joints.q_active[i]) ||
                    !isfinite(est->joints.q_rate_active[i]))
                { bad = 1U; reason = 4U; }
        if (!bad)
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                const LegState_t *leg = &est->joints.leg[i];
                if (!isfinite(leg->length) || !isfinite(leg->length_dot) ||
                    !isfinite(leg->swing) || !isfinite(leg->swing_dot))
                { bad = 1U; reason = 5U; break; }
                if (leg->length < 0.075f || leg->length > LEG_KIN_LEN_MAX + 0.080f)
                { bad = 1U; reason = 6U; break; }
            }
        if (bad || (uint32_t)(r->io.now_ms - r->t0) > REC_TIMEOUT_MS)
        {
            if (!bad) reason = 8U;
            r->fall_stop_reason = reason;
            *r->io.hard_stop = 1U;
            return 0;
        }
    }
    if (*r->io.hard_stop)
        return 0;

    /* ---- 姿态与观测 ----
     * 竖直方向用 IMU 原始竖加速度, 不用四元数: 文档 13.6 明确倒地后姿态解算
     * 可能跨过奇异区、收敛到错误分支; 仿真里 180°/±90° 翻转后 up_b 会反号,
     * 而 a_z 始终可靠。 */
    up = isfinite(az) ? rec_clamp(az / 9.81f, -1.0f, 1.0f)
                      : ((raw->imu.tilt_valid && isfinite(raw->imu.up_b[2]))
                             ? raw->imu.up_b[2] : 0.0f);
    upright_pose = up > REC_FALL_UPRIGHT;
    upright_ready = upright_pose && raw->imu.tilt_valid &&
                    fabsf(pitch) < REC_FALL_UPRIGHT_PITCH &&
                    fabsf(roll) < REC_FALL_UPRIGHT_ROLL &&
                    fabsf(ctx->state.s_dot) < REC_FALL_UPRIGHT_SPEED &&
                    fabsf(ctx->state.theta_b_dot) < REC_FALL_UPRIGHT_RATE &&
                    fabsf(raw->imu.gyro[0]) < REC_FALL_UPRIGHT_RATE;
    same_side = ((est->joints.leg[0].swing >= 0.0f) ==
                 (est->joints.leg[1].swing >= 0.0f)) ? 1U : 0U;

    /* 观测量 (USB/Ozone) */
    {
        float v_l = raw->wheel_omega[0] * WHEEL_DIR_SIGN_LEFT * MODEL_R_WHEEL;
        float v_r = raw->wheel_omega[1] * WHEEL_DIR_SIGN_RIGHT * MODEL_R_WHEEL;
        r->v_ground = 0.5f * (v_l + v_r);
        r->v_body = ctx->state.s_dot;
        r->w_l = raw->wheel_omega[0];
        r->w_r = raw->wheel_omega[1];
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            if (est->joints.leg[i].length > r->len_max)
                r->len_max = est->joints.leg[i].length;
    }

#ifndef HOST_SIM
    /* 高频振荡周期 (诊断): 虚拟摆角速率过零 -> 全周期 */
    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
    {
        float sd = est->joints.leg[i].swing_dot;
        int8_t st = r->osc_state[i];
        if (sd > 0.3f) st = 1;
        else if (sd < -0.3f) st = -1;
        if (st == 1 && r->osc_state[i] != 1)
        {
            uint64_t now_us = DWT_GetTimeline_us();
            if (r->osc_last_us[i] != 0U)
            {
                uint64_t p = now_us - r->osc_last_us[i];
                if (p > 200U && p < 200000U)
                    r->osc_period_us[i] = (uint32_t)p;
            }
            r->osc_last_us[i] = now_us;
        }
        r->osc_state[i] = st;
    }
#endif

    /* 40 ms 一阶低通腿摆/腿长速率: DM 500 Hz 反馈 + CAN 延迟下,
     * 直接用原始 swing_dot 做 D 项会形成 30~40 Hz 负载无关高频极限环
     * (台架 P 保持 kd=8 实测过同现象). DrawBack 的摆矩 PD 用滤波值。 */
    {
        float alpha = dt / (0.040f + dt);
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            float swd = est->joints.leg[i].swing_dot;
            float lnd = est->joints.leg[i].length_dot;
            if (isfinite(swd))
                r->fall_swing_rate_f[i] += (swd - r->fall_swing_rate_f[i]) * alpha;
            if (isfinite(lnd))
                r->fall_len_rate_f[i] += (lnd - r->fall_len_rate_f[i]) * alpha;
        }
    }

    /* 上台阶 Return 后进入 Recovery: 如果进入时姿态、角速率和双轮触地
     * 已经满足 Recovery 交接判据, 说明不需要翻身/DrawBack, 直接走
     * Recovery 的交接复位返回 MATURE; 否则继续常规倒地恢复流程。 */
    if (r->phase == FSM_RECOVERY_FALL_INIT &&
        ctx->last_mode == CHASSIS_MODE_STEP && upright_ready &&
        detect != 0 && detect->on_ground[0] && detect->on_ground[1] &&
        !detect->liftoff)
        return rec_return(r, ctx);

    switch (r->phase)
    {
    case FSM_RECOVERY_FALL_INIT:
        /* 式121: 复位计数, l_ref=l_max, 按竖加速度分支 */
        r->over_cnt = 0U;
        r->stable_cnt = 0U;
        r->sweep_dir = 1;
        r->phase_timer = 0.0f;
        r->no_contact_timer = 0.0f;
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            r->stuck_timer[i] = 0.0f;
            r->len_ref[i] = LEG_KIN_LEN_MAX;
            r->fall_swing[i] = est->joints.leg[i].swing;
            ctx->ref.leg_len[i] = LEG_KIN_LEN_MAX;
        }
        if (isfinite(az) && az > 0.4f * 9.81f)
            r->phase = FSM_RECOVERY_FALL_YAW_FRONT;
        else
            r->phase = FSM_RECOVERY_FALL_TURN_OVER;
        break;

    case FSM_RECOVERY_FALL_TURN_OVER:
        /* 两腿共用虚拟角: 目标 = 实测平均 + 固定偏移, 每拍重设 */
        {
            /* 方向按俯仰符号选择 (参考 chassis 的 FALLING_DOWN), 每拍重新
             * 判断; 两腿共用"实测平均 + 固定偏移"的同步目标。
             * 已翻正时停止主动扫掠, 只保持当前姿态等 N_over 计数完成. */
            float avg = 0.5f * (est->joints.leg[0].swing +
                                est->joints.leg[1].swing);
            /* 朝向世界"下方"扫: 机体坐标系下腿摆角等于 theta_b 时,
             * 虚拟腿在世界系竖直向下 (θ_world = θ_leg - θ_b = 0)。
             * 误差大时朝它转, 误差小时保持当前扫掠方向继续转,
             * 避免在正对下方时抖动。 */
            float e_down = remainderf(pitch - avg, 6.28318531f);
            float dir = (fabsf(e_down) < 0.25f)
                            ? (float)r->sweep_dir
                            : ((e_down > 0.0f) ? 1.0f : -1.0f);
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                len_tgt[i] = LEG_KIN_LEN_MAX;
                sw_tgt[i] = upright_pose ? est->joints.leg[i].swing
                                         : avg + dir * REC_FALL_TURN_OFFSET;
            }
            /* 侧躺 (|roll|>1rad) 时纯矢状面扫掠无法把机体滚回来:
             * 两腿给相反偏移, 用腿部反作用力矩把机体往侧向掀。 */
            if (!upright_pose && fabsf(roll) > 1.20f)
            {
                float rock = (roll > 0.0f ? 0.60f : -0.60f);
                sw_tgt[0] -= rock;   /* leg[0] = 左 */
                sw_tgt[1] += rock;   /* leg[1] = 右 */
            }
            rec_joint_track(r, est, len_tgt, sw_tgt, dt, 0U,
                            REC_JOINT_KP, REC_JOINT_KD, 0U);
            r->output_valid = 1U;
            ctx->ref.leg_len[0] = ctx->ref.leg_len[1] = LEG_KIN_LEN_MAX;
            ctx->ref.leg_swing[0] = sw_tgt[0];
            ctx->ref.leg_swing[1] = sw_tgt[1];

            /* 无接触脱困: 仰躺/侧躺时机体可能压在顶面上, 腿在空气里扫。
             * 0.8 s 内两轮/腿都没有地面支撑就反向, 尝试另一侧找地面。 */
            {
                uint8_t contact = 0U;
                if (detect)
                    contact = (uint8_t)(detect->on_ground[0] ||
                                        detect->on_ground[1]);
                if (!contact &&
                    est->support.force[0] + est->support.force[1] < 5.0f)
                    r->no_contact_timer += dt;
                else
                    r->no_contact_timer = 0.0f;
                if (r->no_contact_timer > 0.8f)
                {
                    r->sweep_dir = (int8_t)(-r->sweep_dir);
                    r->no_contact_timer = 0.0f;
                    r->stuck_timer[0] = r->stuck_timer[1] = 0.0f;
                }
            }

            /* 卡死: 任一腿几乎不转 600 ms -> 反向 */
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                r->stuck_timer[i] =
                    (fabsf(est->joints.leg[i].swing_dot) < REC_FALL_STUCK_RATE)
                        ? r->stuck_timer[i] + dt : 0.0f;
            if (r->stuck_timer[0] >= REC_FALL_STUCK_TIME ||
                r->stuck_timer[1] >= REC_FALL_STUCK_TIME)
            {
                r->sweep_dir = (int8_t)(-r->sweep_dir);
                r->stuck_timer[0] = r->stuck_timer[1] = 0.0f;
            }

            /* 式122: 惩罚计数, 要求两腿同边; 机体已经水平稳定时
             * (两腿不同边也能被 DrawBack 收拢) 允许直接计数。 */
            if (upright_pose &&
                (same_side || (fabsf(pitch) < 0.40f && fabsf(roll) < 0.30f)))
                r->over_cnt = r->over_cnt < REC_FALL_OVER_TICKS
                                  ? (uint16_t)(r->over_cnt + 1U)
                                  : REC_FALL_OVER_TICKS;
            else
                r->over_cnt /= 2U;
            r->stable_cnt = r->over_cnt;
            if (r->over_cnt >= REC_FALL_OVER_TICKS)
            {
                r->phase = FSM_RECOVERY_FALL_YAW_FRONT;
                r->phase_timer = 0.0f;
                r->over_cnt = 0U;
                r->stable_cnt = 0U;
                r->stuck_timer[0] = r->stuck_timer[1] = 0.0f;
            }
        }
        break;

    case FSM_RECOVERY_FALL_YAW_FRONT:
        /* 底盘板没有云台执行器: 通过 0x316 STATUS.flags YAW_ALIGN_REQ 请求云台板
         * 把 yaw 按就近原则转到朝前(0°)/朝后(±180°); 等 0x313 HEADING.flags
         * YAW_ALIGNED 或超时后收腿. 无云台通信时 (指针 NULL / 超时) 直接通过. */
        r->phase_timer += dt;
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            len_tgt[i] = est->joints.leg[i].length;
            sw_tgt[i] = est->joints.leg[i].swing;
        }
        if (!upright_ready)
        {
            /* 姿态又倒了: 回 TurnOver 重新找支撑, 本拍保持姿态 */
            rec_joint_track(r, est, len_tgt, sw_tgt, dt, 0U,
                            REC_JOINT_KP, REC_JOINT_KD, 0U);
            r->output_valid = 1U;
            r->phase = FSM_RECOVERY_FALL_TURN_OVER;
            r->over_cnt = 0U;
            r->stuck_timer[0] = r->stuck_timer[1] = 0.0f;
            break;
        }
        {
            uint8_t aligned = 1U;
            if (r->io.gimbal_yaw_aligned != 0)
                aligned = (*r->io.gimbal_yaw_aligned) ? 1U : 0U;
            if (!aligned && r->phase_timer < REC_FALL_YAW_ALIGN_TIMEOUT)
            {
                /* 等云台 yaw 对齐朝前/朝后: 保持当前姿态 */
                rec_joint_track(r, est, len_tgt, sw_tgt, dt, 0U,
                                REC_JOINT_KP, REC_JOINT_KD, 0U);
                r->output_valid = 1U;
                break;
            }
        }
#if REC_FALL_SWING_ENABLE
        /* 对齐完成或超时, 且翻正稳定: 进入 Swing, 初始化两腿各自的
         * 摆角/腿长参考与卡死状态 (文档 13.6 SwingPhase 两腿独立). */
        r->phase = FSM_RECOVERY_FALL_SWING;
        r->phase_timer = 0.0f;
        for (i = 0; i < 4; ++i)
            r->joint_integ[i] = 0.0f;
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            r->swing_stuck[i] = 0U;
            r->swing_escape[i] = 0U;
            r->stuck_timer[i] = 0.0f;
            r->fall_swing[i] = isfinite(est->joints.leg[i].swing)
                                   ? est->joints.leg[i].swing : 0.0f;
            /* 预备角 80° 在展开角上有 ±2π 分支; 从车前方(<0)摆动时必须
             * 经车上方 (-180° 附近) 绕到 -280°(≡+80°), 不能穿过下方 0°. */
            r->swing_target[i] = (r->fall_swing[i] < 0.0f)
                                     ? (REC_SWING_ANGLE - REC_SWING_TWO_PI)
                                     : REC_SWING_ANGLE;
            r->len_ref[i] = isfinite(est->joints.leg[i].length)
                                ? est->joints.leg[i].length : LEG_KIN_LEN_MAX;
        }
        /* fall through */

    case FSM_RECOVERY_FALL_SWING:
        r->phase_timer += dt;
        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
        {
            const LegState_t *leg = &est->joints.leg[i];
            float l_now = isfinite(leg->length) ? leg->length : LEG_KIN_LEN_MAX;
            float sw_now = isfinite(leg->swing) ? leg->swing : 0.0f;
            float swd = isfinite(leg->swing_dot) ? leg->swing_dot : 0.0f;
            /* Swing 只摆腿, 腿不承重也不伸缩: 腿长参考保持进入时实测值. */
            float tgt_len = r->len_ref[i];
            float tgt_sw = r->swing_target[i];
            float escape_vert = (r->swing_target[i] < 0.0f)
                                    ? -REC_SWING_PI : REC_SWING_PI;
            float step_sw = REC_SWING_RATE * dt;
            float step_len = REC_SWING_LEN_RATE * dt;

            if (r->swing_escape[i] == 1U)
            {
                /* BackToVertical: 只转到上方垂直 (±180°), 不收腿 */
                tgt_sw = escape_vert;
                if (fabsf(remainderf(sw_now - escape_vert,
                                     REC_SWING_TWO_PI)) < REC_SWING_VERTICAL_ERR)
                    r->swing_escape[i] = 2U;
            }
            else if (r->swing_escape[i] == 2U)
            {
                /* ToFinal: 保持当前腿长, 以 60°/s 转向预备角 */
                tgt_sw = r->swing_target[i];
            }

            /* 摆角/腿长参考限速 (每腿独立) */
            if (tgt_sw > r->fall_swing[i] + step_sw)
                r->fall_swing[i] += step_sw;
            else if (tgt_sw < r->fall_swing[i] - step_sw)
                r->fall_swing[i] -= step_sw;
            else
                r->fall_swing[i] = tgt_sw;

            if (tgt_len > r->len_ref[i] + step_len)
                r->len_ref[i] += step_len;
            else if (tgt_len < r->len_ref[i] - step_len)
                r->len_ref[i] -= step_len;
            else
                r->len_ref[i] = tgt_len;

            /* 式123 卡死判据: 腿伸长态 && 几乎不转 && 未到目标 -> 600ms */
            if (r->swing_escape[i] == 0U && !r->swing_stuck[i] &&
                l_now > 0.30f &&
                fabsf(swd) < REC_SWING_STUCK_RATE &&
                fabsf(remainderf(sw_now - r->swing_target[i],
                                 REC_SWING_TWO_PI)) > REC_SWING_STUCK_ERR)
                r->stuck_timer[i] += dt;
            else if (r->swing_escape[i] == 0U)
                r->stuck_timer[i] = 0.0f;

            if (r->swing_escape[i] == 0U && !r->swing_stuck[i] &&
                r->stuck_timer[i] >= REC_SWING_STUCK_TIME)
            {
                r->swing_stuck[i] = 1U;
                r->swing_escape[i] = 1U; /* BackToVertical */
                r->stuck_timer[i] = 0.0f;
            }

            len_tgt[i] = r->len_ref[i];
            sw_tgt[i] = r->fall_swing[i];
            ctx->ref.leg_len[i] = len_tgt[i];
            ctx->ref.leg_swing[i] = sw_tgt[i];
            ctx->ref.leg_swing_dot[i] = 0.0f;
        }
        rec_joint_track(r, est, len_tgt, sw_tgt, dt, 0U,
                        REC_SWING_JOINT_KP, REC_SWING_JOINT_KD, 1U);
        r->output_valid = 1U;

        /* Swing 只要求摆到 |swing|<90° 即完成, 直接交给 DrawBack
         * (DrawBack 首拍 soft≈0, 相当于平滑卸力). */
        {
            float sw0 = isfinite(est->joints.leg[0].swing)
                            ? remainderf(est->joints.leg[0].swing,
                                         REC_SWING_TWO_PI) : 9.0f;
            float sw1 = isfinite(est->joints.leg[1].swing)
                            ? remainderf(est->joints.leg[1].swing,
                                         REC_SWING_TWO_PI) : 9.0f;
            if (!(fabsf(sw0) < REC_SWING_EXIT_ANGLE &&
                  fabsf(sw1) < REC_SWING_EXIT_ANGLE))
                break;
        }
#endif
        /* 摆腿到位: 初始化 DrawBack 参考, 当拍直接执行 (fall through) */
        r->phase = FSM_RECOVERY_FALL_DRAW_BACK;
        r->phase_timer = 0.0f;
        r->draw_time = 0.0f;
        r->draw_stage = 0U;
        for (i = 0; i < 4; ++i)
            r->joint_integ[i] = 0.0f;
        {
            /* 两腿共用同一参考 (取均值), 保证左右同步: 起点不同时
             * 各自斜坡会一直差一段, 长的那条要靠位置环追上. */
            float l_avg = 0.5f * (est->joints.leg[0].length +
                                  est->joints.leg[1].length);
            float sw_avg = 0.5f * (est->joints.leg[0].swing +
                                   est->joints.leg[1].swing);
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                r->fall_swing[i] = sw_avg;
                r->fall_swing_integ[i] = 0.0f;
                r->len_ref[i] = l_avg;
            }
        }
        /* fall through */

    case FSM_RECOVERY_FALL_DRAW_BACK:
        r->draw_time += dt;
        /* 式125 + 实车基线:
         *   腿长参考 130mm, 摆角参考 0 (摆腿到 0°);
         *   腿长不再用关节位置环硬顶, 改走 LegLengthCtrl (PID+重力前馈):
         *   前馈系数按实测单腿承重从 0 逐步升到 1, 车体离地、重量真正
         *   压到腿上时才把体重托住, 不会一开始就用空载 FF 把车顶飞。
         *   摆角用虚拟摆矩 PD 跟踪 0; |pitch|>0.20 时给反向 ±0.20 压车头。
         *   轮矩在附着限 ±2N·m 内参与正起 (轮子是支点, 不能只当稳定器)。 */
        if (r->draw_stage == 0U &&
            fabsf(r->fall_swing[0]) < 0.05f &&
            fabsf(r->fall_swing[1]) < 0.05f)
            r->draw_stage = 1U;
        if (r->draw_stage == 1U &&
            (fabsf(pitch) <= 0.20f ||
             (fabsf(est->joints.leg[0].swing) <= REC_DRAW_ANGLE &&
              fabsf(est->joints.leg[1].swing) <= REC_DRAW_ANGLE)))
            r->draw_stage = 2U;

        {
            LegLengthCtrl_t *lc = r->io.leg_ctrl;
            float soft = r->draw_time / 0.30f;
            float lmin = fminf(est->joints.leg[0].length,
                               est->joints.leg[1].length);
            if (soft > 1.0f) soft = 1.0f;
            if (soft < 0.0f) soft = 0.0f;
            soft = soft * soft * (3.0f - 2.0f * soft);
            lc->output_scale = soft;
            /* 重力前馈: 双进度前馈 (摆角进度 × 腿长进度)。
             *   θ_world = θ_leg - θ_b (与 LegLengthCtrl 同一约定)
             * 摆角 40°->20° 与腿长 160->120mm 都线性爬升, 0.5s 限速,
             * 过冲保护: 腿长超参考 0~30mm 时前馈连续降回 0。
             * 不再乘实测 support 承重比例: 气弹簧补偿开启后电机力矩
             * 大部分用于抵弹簧, 真实地面支撑力在 DrawBack 起始段
             * 测不出来, 会让前馈永远锁 0 (实车平趴姿态死锁, 俯仰掉到
             * -22° 仍不撑腿); 几何进度在离地/无负载时由腿长/摆角
             * 条件和过冲保护兜底。 */
            float theta_w[CHASSIS_LEG_NUM];
            float wmax = 0.0f;
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                theta_w[i] = est->joints.leg[i].swing - ctx->state.theta_b;
                if (fabsf(theta_w[i]) > wmax) wmax = fabsf(theta_w[i]);
            }
            float ang_prog = rec_clamp(
                (REC_DRAW_FF_ANG_START - wmax) /
                (REC_DRAW_FF_ANG_START - REC_DRAW_FF_ANG_FULL), 0.0f, 1.0f);
            float len_prog = rec_clamp(
                (REC_DRAW_FF_START_LEN - lmin) * (1.0f / 0.040f), 0.0f, 1.0f);
            float ff_tgt = ang_prog * len_prog;
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                float over = est->joints.leg[i].length - r->len_ref[i];
                float ldot = est->joints.leg[i].length_dot;
                /* 只在腿真的向外过冲时衰减前馈; 收腿参考下降时实际腿长
                 * 暂时大于 ref 是正常滞后, 不能把支撑前馈清零. */
                if (over > 0.0f && isfinite(ldot) && ldot > 0.02f)
                {
                    float sc = 1.0f - over / 0.030f;
                    if (sc < 0.0f) sc = 0.0f;
                    if (sc < ff_tgt) ff_tgt = sc;
                }
            }
            r->ff_scale += rec_clamp(ff_tgt - r->ff_scale,
                                     -REC_DRAW_FF_RATE * dt,
                                     REC_DRAW_FF_RATE * dt);
            r->ff_scale = rec_clamp(r->ff_scale, 0.0f, 1.0f);
            lc->gravity_scale = r->ff_scale;
            lc->vel_ref = 0.0f;
            lc->extend_assist = 1.0f;
            /* 承重后阻尼跟着前馈一起爬: 悬空 40 -> 承重 120,
             * 否则腿被车重压穿 (120 目标实测掉到 92mm, 轮子顶死车体). */
            lc->damp = 40.0f + 80.0f * r->ff_scale;
            {
                float threshold = fminf(0.148f,
                                        RECOVERY_HANDOVER_LENGTH_M - 0.003f);
                float brk = 0.0f;
                if (isfinite(lmin) && lmin < threshold)
                    brk = rec_clamp(90.0f * (threshold - lmin) / 0.020f,
                                    0.0f, 90.0f);
                lc->breakaway = brk;
            }
            /* 横滚差动: 与 MATURE 同一套 (tan(roll) + roll_rate), 只做
             * 左右腿长偏置; 公共参考 r->len_ref 两腿完全一致, 所以两腿
             * 仍然同步 (左右各 ±dh, 均值和相位都不变), 偏置限幅 ±12mm。 */
            {
                float tg = tanf(raw->imu.roll);
                float gr = raw->imu.gyro[0];
                float dh = 0.0f;
                if (isfinite(tg) && isfinite(gr))
                    dh = rec_clamp(-MATURE_ROLL_KP * tg - MATURE_ROLL_KD * gr,
                                   -REC_DRAW_ROLL_OFF_MAX,
                                   REC_DRAW_ROLL_OFF_MAX);
                r->roll_off = dh;
            }
            for (i = 0; i < CHASSIS_LEG_NUM; ++i)
            {
                float sw_goal = (r->draw_stage == 1U) ?
                                -copysignf(REC_DRAW_KICK_ANGLE, pitch) :
                                REC_DRAW_STAND_SWING;
                float sw_ref, m, l_ref;
                /* 摆角优先: 摆角还大 (>~20°) 时腿长环/解耦/气弹簧全部关闭,
                 * 关节力矩 100% 留给摆角环; 让车重自然把腿压短, len_ref
                 * 跟随实测压缩腿长. 摆到 ~20°→8.6° 再按 fold_gate 缓慢
                 * 接回腿长环主动收腿(此时摆动所需力矩已小, 腿长也容易卡住). */
                float sw_abs = fmaxf(fabsf(est->joints.leg[0].swing),
                                     fabsf(est->joints.leg[1].swing));
                float fold_gate = rec_clamp(
                    (REC_DRAW_FOLD_START - sw_abs) /
                    (REC_DRAW_FOLD_START - REC_DRAW_FOLD_FULL), 0.0f, 1.0f);
                if (fold_gate <= 0.0f)
                {
                    float l_now = est->joints.leg[i].length;
                    if (isfinite(l_now))
                        r->len_ref[i] = rec_clamp(l_now, LEG_KIN_LEN_MIN,
                                                  LEG_KIN_LEN_MAX);
                }
                else
                {
                    float l_tgt = RECOVERY_HANDOVER_LENGTH_M;
                    float l_rate = REC_DRAW_LEN_RATE * fold_gate;
                    r->len_ref[i] += rec_clamp(l_tgt - r->len_ref[i],
                                               -l_rate * dt, l_rate * dt);
                }
                l_ref = r->len_ref[i] +
                    ((i == LEG_SIDE_LEFT) ? r->roll_off : -r->roll_off);
                {
                    float len_floor =
                        (fabsf(est->joints.leg[i].swing) <=
                         REC_DRAW_SMALL_SWING)
                            ? REC_DRAW_LEN_FLOOR_SMALL : REC_DRAW_LEN_FLOOR;
                    if (l_ref < len_floor) l_ref = len_floor;
                }
                r->fall_swing[i] += rec_clamp(sw_goal - r->fall_swing[i],
                                              -REC_DRAW_SWING_RATE * dt,
                                              REC_DRAW_SWING_RATE * dt);
                sw_ref = r->fall_swing[i];
                if (fold_gate > 0.0f)
                {
                    lc->swing_only[i] = 0U;
                    /* 与台架一致: DM 反馈 500Hz, 腿长 PID 也在 500Hz 更新;
                     * 1kHz 更新会让 D 项在两次相同测量间跳变 (台架注释实测
                     * 高频振荡), 力抖起来, 腿长反而控不住。 */
                    if ((r->io.tick % 2U) == 0U)
                    {
                        (void)LegLengthCtrl_Update(lc, i, &est->joints.leg[i],
                                                   l_ref, 0.002f);
                        lc->force[i] *= fold_gate;
                    }
                }
                else
                {
                    lc->swing_only[i] = 1U;
                    lc->force[i] = 0.0f;
                    lc->moment[i] = 0.0f;
                    lc->gas_moment[i] = 0.0f;
                    lc->gas_front_torque[i] = 0.0f;
                }
                m = -(REC_DRAW_SWING_KP *
                          (est->joints.leg[i].swing - sw_ref) +
                      REC_DRAW_SWING_KD * r->fall_swing_rate_f[i]);
                /* 重力前馈摆矩: 地面反力 -N l sinθ (θ>0 时把腿继续往后
                 * 推) + 腿自重 m_l g lb sin(θ+phi_b)。恢复阶段没有 LQR
                 * 的 u_d 配平, 必须由摆角环叠加; 已含 gravity_scale 门控
                 * (悬空/未承重时自动淡出)。 */
                m += lc->moment[i];
                m *= soft;
                out->leg_torque[i] = rec_clamp(m, -REC_DRAW_SWING_M_MAX,
                                               REC_DRAW_SWING_M_MAX);
                ctx->ref.leg_len[i] = l_ref;
                ctx->ref.leg_swing[i] = sw_ref;
            }
            r->joint_tau_valid = 0U;
            r->output_valid = 1U;
        }

        /* 恢复段轮矩固定 0: 实测短腿/趴姿下单靠轮矩 SIMPLE_BALANCE
         * 会把轮子推到 40+ rad/s 并把 pitch 甩到 ±22°; 车体靠腿撑住、
         * 摆到 0 后直接交 LQR, 俯仰交给 LQR 接管。 */
        out->wheel_torque[0] = 0.0f;
        out->wheel_torque[1] = 0.0f;

        /* 式125 退出 (l_min 取交接高度) + 承重准入 */
        /* 交接条件连续满足 50 ms 才切 LQR: 单拍瞬时穿越 (俯仰/触地抖动)
         * 会造成大姿态交接, LQR 接不住。 */
        {
            uint32_t b = 0U;
            if (fabsf(est->joints.leg[0].length - RECOVERY_HANDOVER_LENGTH_M) <
                REC_DRAW_FINAL_LEN_TOL) b |= 1U << 0;
            if (fabsf(est->joints.leg[1].length - RECOVERY_HANDOVER_LENGTH_M) <
                REC_DRAW_FINAL_LEN_TOL) b |= 1U << 1;
            if (fabsf(est->joints.leg[0].length - est->joints.leg[1].length) <
                REC_DRAW_LEN_DIFF) b |= 1U << 2;
            if (fabsf(est->joints.leg[0].swing) <= REC_DRAW_ANGLE)
                b |= 1U << 3;
            if (fabsf(est->joints.leg[1].swing) <= REC_DRAW_ANGLE)
                b |= 1U << 4;
            if (fabsf(pitch) < REC_DRAW_PITCH) b |= 1U << 5;
            if (fabsf(roll) < REC_DRAW_ROLL) b |= 1U << 6;
            if (detect && detect->on_ground[0] && detect->on_ground[1])
                b |= 1U << 7;
            if (raw->imu.tilt_valid) b |= 1U << 8;
            if (up > REC_FALL_UPRIGHT) b |= 1U << 9;
            if (StandupHandover_Ready(r->io.handover, r->io.observation))
                b |= 1U << 10;
            r->exit_bits = b;
            {
                /* 必须已经进入 stage2 (摆角参考已回 0、pitch 曾 <=0.20)
                 * 且当前俯仰/摆角都收紧后才交接; 否则实车 0.35s 就在
                 * pitch≈-19°、摆角 16° 提前交给 LQR, 接不住又摔回去. */
                uint8_t settled =
                    fabsf(est->joints.leg[0].length_dot) < 0.05f &&
                    fabsf(est->joints.leg[1].length_dot) < 0.05f &&
                    fabsf(est->joints.leg[0].swing_dot) < 0.20f &&
                    fabsf(est->joints.leg[1].swing_dot) < 0.20f;
                uint8_t ok = (b == 0x7FFU) && (r->draw_stage == 2U) && settled &&
                    (fabsf(ctx->state.theta_b_dot) < REC_DRAW_PITCH_RATE);
                r->stable_cnt = ok ? (r->stable_cnt < 150U ?
                                      (uint16_t)(r->stable_cnt + 1U) : 150U) : 0U;
            }
            if (r->stable_cnt >= 150U && !RECOVERY_HOLD_AT_STAND)
                return rec_return(r, ctx);
        }
        break;

    case FSM_RECOVERY_FALL_RETURN:
        return rec_return(r, ctx);

    default:
        r->fall_stop_reason = 9U; /* 非法相位 */
        *r->io.hard_stop = 1U;
        return 0;
    }
    return 0;
}

/* ---- 台架起身 (CHASSIS_RECOVERY_FALL_SEQ=0 的旧布局): 零力矩保持 ---- */
#if !CHASSIS_RECOVERY_FALL_SEQ
static int rec_bench_step(FsmRecovery_t *r, ChassisCtx_t *ctx, float dt)
{
    ChassisVirtualInput_t *out = &ctx->input;
    (void)dt;
    r->output_valid = 0U;
    r->joint_tau_valid = 0U;
    memset(out, 0, sizeof(*out));
    if (!r->io.armed || !r->io.leg_ctrl)
        return 0;
    r->io.leg_ctrl->force[0] = r->io.leg_ctrl->force[1] = 0.0f;
    r->output_valid = 1U;
    if ((uint32_t)(r->io.now_ms - r->t0) > REC_BENCH_TIMEOUT_MS)
        *r->io.hard_stop = 1U;
    return 0;
}
#endif

void FsmRecovery_Bind(FsmRecovery_t *r, const FsmRecoveryIo *io)
{
    if (r == 0 || io == 0)
        return;
    r->io = *io;
}

void FsmRecovery_Enter(FsmRecovery_t *r, ChassisCtx_t *ctx)
{
    int k;

    (void)ctx;
    if (r == 0)
        return;

    r->phase = FSM_RECOVERY_IDLE;
    r->time = r->total_time = r->phase_timer = r->draw_time = 0.0f;
    if (r->io.leg_ctrl != 0)
    {
        /* 重新进入 Recovery 时彻底清腿长环状态: 之前只清 PID/部分字段,
         * 上一次 Mature/Jump/Step 留下的 gravity_ff_scale/滤波/输出状态
         * 会让 DrawBack 的重力前馈为 0 或带陈旧阻尼, 腿抬一下就没力. */
        LegLengthCtrl_Init(r->io.leg_ctrl);
        r->io.leg_ctrl->output_scale = 1.0f;
    }
    if (r->io.balance != 0)
        BalanceControl_SetLesoEnabled(r->io.balance, 0U);
    r->active = 0U;
    r->completed = 0U;
    r->output_valid = 0U;
    r->joint_tau_valid = 0U;
    r->exit_bits = 0U;
    r->armed_prev = 0U;
    r->run_started = 0U;
    r->stable_cnt = 0U;
    r->over_cnt = 0U;
    r->sweep_dir = 1;
    r->sweep_accum = 0.0f;
    r->draw_stage = 0U;
    r->ff_scale = 0.0f;
    r->fall_stop_reason = 0U;
    r->len_max = 0.0f;
    r->v_ground = r->v_body = 0.0f;
    r->w_l = r->w_r = 0.0f;
    r->guard_wheel_f = r->guard_sdot_f = 0.0f;
    for (k = 0; k < CHASSIS_LEG_NUM; ++k)
    {
        r->fall_swing[k] = 0.0f;
        r->fall_swing_integ[k] = 0.0f;
        r->swing_stuck[k] = 0U;
        r->swing_escape[k] = 0U;
        r->swing_target[k] = 0.0f;
        r->fall_len_rate_f[k] = 0.0f;
        r->fall_swing_rate_f[k] = 0.0f;
        r->stuck_timer[k] = 0.0f;
        r->no_contact_timer = 0.0f;
        r->start_len[k] = 0.0f;
        r->h0[k] = 0.0f;
        r->h_ref[k] = 0.0f;
        r->len_ref[k] = 0.0f;
        r->len_rate_f[k] = 0.0f;
        r->m_theta[k] = 0.0f;
        r->osc_last_us[k] = 0U;
        r->osc_period_us[k] = 0U;
        r->osc_state[k] = 0;
    }
    for (k = 0; k < 4; ++k)
    {
        r->joint_tau[k] = 0.0f;
        r->joint_integ[k] = 0.0f;
        r->joint_rate_f[k] = 0.0f;
    }

    if (r->io.handover)
        StandupHandover_Reset(r->io.handover);
    r->t0 = r->io.now_ms;

    if (!r->io.armed || r->io.estimator == 0 || r->io.leg_ctrl == 0 ||
        r->io.ctx == 0)
        return;
    r->run_started = 1U;

    for (k = 0; k < CHASSIS_LEG_NUM; ++k)
    {
        float l = r->io.estimator->joints.leg[k].length;
        float sw = r->io.estimator->joints.leg[k].swing;
        if (!isfinite(l) || l < LEG_KIN_LEN_MIN - 0.015f ||
            l > LEG_KIN_LEN_MAX + 0.015f)
            l = LEG_KIN_LEN_MAX;
        if (!isfinite(sw))
            sw = 0.0f;
        r->start_len[k] = l;
        r->h0[k] = l * cosf(sw);
        r->h_ref[k] = r->h0[k];
        r->len_ref[k] = l;
        r->fall_swing[k] = sw;
        PIDReset(&r->io.leg_ctrl->pid[k]);
        r->io.leg_ctrl->support_trim[k] = 0.0f;
    }
    r->h0_sym = 0.5f * (r->h0[0] + r->h0[1]);
    r->io.leg_ctrl->len_rate_f[0] = 0.0f;
    r->io.leg_ctrl->len_rate_f[1] = 0.0f;
    r->io.leg_ctrl->breakaway = 0.0f;

#if CHASSIS_RECOVERY_FALL_SEQ
    StandupHandover_SetHeightTarget(r->io.handover, RECOVERY_HANDOVER_LENGTH_M);
    r->seq_fall = 1U;
    r->active = 1U;
    r->phase = FSM_RECOVERY_FALL_INIT;
    for (k = 0; k < CHASSIS_LEG_NUM; ++k)
        r->io.ctx->ref.leg_len[k] = r->start_len[k];
#else
    r->seq_fall = 0U;
    r->active = 1U;
    r->phase = FSM_RECOVERY_ALIGN;
#endif
}

int FsmRecovery_Step(FsmRecovery_t *r, ChassisCtx_t *ctx,
                     const ChassisDetect_t *detect, float dt)
{
    if (r == 0 || ctx == 0)
        return 1;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;

    r->completed = 0U;
    r->output_valid = 0U;
    r->joint_tau_valid = 0U;

    if (!r->io.armed)
    {
        r->run_started = 0U;
        r->active = 0U;
        return 0;
    }
    if (!r->run_started)
        FsmRecovery_Enter(r, ctx);
    r->time += dt;
    r->total_time += dt;

    if (r->io.armed && !r->armed_prev)
        r->t0 = r->io.now_ms;
    r->armed_prev = r->io.armed;

    if (r->phase == FSM_RECOVERY_DONE)
    {
        r->completed = 1U;
        return 1;
    }
    if (r->seq_fall)
        return rec_fall_step(r, ctx, detect, dt);
#if !CHASSIS_RECOVERY_FALL_SEQ
    return rec_bench_step(r, ctx, dt);
#else
    return 0;
#endif
}
