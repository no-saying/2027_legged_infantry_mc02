/**
 * @file chassis.c
 * @brief 底盘 1 kHz 调度壳
 *
 * 1 kHz: 传感器快照 -> 估计层 -> 状态机 -> 起身/LQR 控制 -> 输出映射
 * 200 Hz: 检测层 (触地/异常/台阶/起跳窗/过坎)
 *
 * 控制参数宏在 chassis_def.h; 台架命令/录波在 chassis_debug/.
 * 未使能 (chassis_balance_arm=0) 或失能时由 MotorSafeHold() 清零力矩。
 */
#include "chassis_internal.h"
#include "power_limit.h"
#include "mpc_force_link.h"
#include "work_mode.h"
#include "chassis_comm.h"
#include "chassis_estimate.h"
#include "chassis_detect.h"
#include "liftoff_knn.h"
#include "gas_spring.h"
#include "chassis_guard.h"
#include "chassis_feedback.h"
#include "wheel_ident.h"

static Chassis_t chassis;

/* 轮毂辨识 (换减速箱后重测摩擦模型/速度环), 见 modules/wheel_ident;
 * 推进在 motor_task (1kHz), 这里只做绑定和命令。 */

/* ---- 安全硬停 ----
 * 起身超速/超时后置位, 强制 estop(全车失能), 只能由操作手重新 B,1
 * (arm 上升沿) 解除。 */
static uint8_t chassis_hard_stop;

/* 调度诊断: ChassisTask 原始 DWT 周期 (ms) 与调用计数 */
static volatile float chassis_loop_dt_ms;
static volatile uint32_t chassis_loop_count;
/* 时间戳诊断: 每次调用入口的 CYCCNT/DWTµs/HAL tick, 以及本次任务体耗时 */
static volatile uint32_t chassis_cyccnt_snap;
static volatile uint32_t chassis_dwt_us_snap;
static volatile uint32_t chassis_body_us;
static volatile uint32_t chassis_tick_snap;

/* ---- 调试观测量 (Ozone/J-Link 可读): 触发现场冻结在 DEAD ---- */
typedef struct
{
    volatile float v_ground; /* 轮速折算地面速度 */
    volatile float v_body;   /* 估计车体速度 */
    volatile float w_l;      /* 左轮速 */
    volatile float w_r;      /* 右轮速 */
    volatile float len_max;  /* 起身期间两腿最大腿长 (峰值保持) */
} ChassisDbgObs;
static ChassisDbgObs chassis_dbg;

/* 安全硬停锁存状态 (USB 遥测诊断用) */
uint8_t ChassisHardStopActive(void)
{
    return chassis_hard_stop;
}

/* 调度诊断: 原始 DWT 周期 (未钳位) 与循环计数, USB 遥测用 */
float ChassisLoopDtMs(void)
{
    return chassis_loop_dt_ms;
}

uint32_t ChassisLoopCount(void)
{
    return chassis_loop_count;
}

uint32_t ChassisCyccntSnap(void) { return chassis_cyccnt_snap; }
uint32_t ChassisDwtUsSnap(void) { return chassis_dwt_us_snap; }
uint32_t ChassisBodyUs(void) { return chassis_body_us; }
uint32_t ChassisTickSnap(void) { return chassis_tick_snap; }

/* 台架调试命令全局已移到 chassis_debug/chassis_debug.c (2026-12-10) */
/* 主控制平衡使能开关 (USB B,1/B,0) */
volatile uint8_t chassis_balance_arm = 0U;
volatile uint8_t chassis_gas_comp_only = 0U; /* 默认关闭(台架安全): 上电不自动起身, 发 B,1 使能 */

/* ---- 起身/倒地恢复 ----
 * 起身序列 (摆正 -> 抬升 -> 交接) 已整体移入 state_machine/fsm_recovery.c,
 * 由 FSM 的 CHASSIS_MODE_RECOVERY 托管; 这里只保留交接状态, LQR 缓交
 * (MATURE) 继续使用。 */
static StandupHandover standup_handover;
static StandupHandoverObservation handover_observation;

#if CHASSIS_DEBUG_ENABLE
/* 台架调试/录波上下文 (2026-12-10) */
static ChassisDebugCtx chassis_debug;
#endif

/* 过死点后的关节空间恢复 (recover_q 方案) 未启用: 现由 swing_recover
 * (摆角回中) + 关节域判据兜底, 避免留下未使用的状态变量。 */

/* 进 MATURE 后的起飞宽限截止时刻: 期间忽略 need_flight */
static uint32_t flight_grace_until;
static uint8_t liftoff_knn_streak;

static void ChassisWheelMotorsInit(void);
static void ChassisLegMotorsInit(void);
static void ChassisSuperCapInit(void);
static void ChassisCommInit(void);
static void MotorSafeHold(void);
static void LegSafeHold(void);

static void ChassisCommInit(void)
{
#ifdef CHASSIS_BOARD
    CANComm_Init_Config_s comm_conf1 = {
        .can_config = { .can_handle = &hcan2,
                        .tx_id = CHASSIS_CAN_ID_C2G_STATE,
                        .rx_id = CHASSIS_CAN_ID_G2C_MOTION },
        .target_struct_len = sizeof(Chassis_Ctrl_Motion_s)
    };
    chassis.can_comm[0] = CANCommInit(&comm_conf1);

    CANComm_Init_Config_s comm_conf2 = {
        .can_config = { .can_handle = &hcan2,
                        .tx_id = CHASSIS_CAN_ID_C2G_LEG,
                        .rx_id = CHASSIS_CAN_ID_G2C_HEADING },
        .target_struct_len = sizeof(Chassis_Ctrl_Heading_s)
    };
    chassis.can_comm[1] = CANCommInit(&comm_conf2);

    CANComm_Init_Config_s comm_conf3 = {
        .can_config = { .can_handle = &hcan2,
                        .tx_id = CHASSIS_CAN_ID_C2G_STATUS,
                        .rx_id = CHASSIS_CAN_ID_G2C_AUX },
        .target_struct_len = sizeof(Chassis_Ctrl_Aux_s)
    };
    chassis.can_comm[2] = CANCommInit(&comm_conf3);

    chassis.sub_cmd = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis.sub_power = SubRegister("power_cmd", sizeof(Chassis_Power_Data_s));
    chassis.pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif
}

void ChassisInit(void)
{
#ifdef CHASSIS_BOARD
    chassis.imu_data = INS_Init();
    chassis.mtf01 = MTF01Init(&huart10, NULL);
#endif
#if CHASSIS_DEBUG_ENABLE
    ChassisDebugUsb_Init();
#endif

    ChassisWheelMotorsInit();
    WheelIdent_Init(&g_wheel_ident, chassis.wheel_motors[0], chassis.wheel_motors[1]);
    ChassisLegMotorsInit();
    ChassisSuperCapInit();
    ChassisCommInit();
    MpcForceLink_Init();

#if CHASSIS_DEBUG_ENABLE
    /* 台架调试/录波上下文 (chassis_debug/) */
    ChassisDebug_Init();
    chassis_debug.raw = &chassis.raw;
    chassis_debug.estimator = &chassis.estimator;
    chassis_debug.ctx = &chassis.ctx;
    chassis_debug.detect = &chassis.detect;
    chassis_debug.virtual_input = &chassis.virtual_input;
    chassis_debug.leg_ctrl = &chassis.leg_ctrl;
    chassis_debug.balance = &chassis.balance;
    chassis_debug.fsm = &chassis.fsm;
    chassis_debug.wheel_motors = chassis.wheel_motors;
    chassis_debug.leg_motors = chassis.leg_motors;
    chassis_debug.handover = &standup_handover;
#endif

#ifdef CHASSIS_BOARD
    USART_H7_SetBaudRateOnly(&huart1, 115200);
    chassis.referee = UITaskInit(&huart1, &chassis.ui_data);
#endif

    {
        Buzzer_config_s buzzer_cfg = {
            .alarm_level = ALARM_LEVEL_HIGH,
            .loudness = 0,
            .octave = OCTAVE_2,
        };
        chassis.buzzer = BuzzerRegister(&buzzer_cfg);
    }

    MotorSafeHold();

    /* 估计/检测/状态机初始化 */
    {
        SensorSnapshotConfig_t scfg;
        int i;
        for (i = 0; i < 4; i++)
            scfg.leg_motors[i] = chassis.leg_motors[i];
        scfg.wheel_motors[0] = chassis.wheel_motors[0];
        scfg.wheel_motors[1] = chassis.wheel_motors[1];
        SensorSnapshot_Init(&scfg);
    }
    ChassisEstimator_Init(&chassis.estimator);
    ContactDetect_Init(&chassis.contact);
    FaultDetect_Init(&chassis.fault);
    StepDetect_Init(&chassis.step);
    JumpWindow_Init(&chassis.jump);
    CrossBank_Init(&chassis.bank);
    FsmCore_Init(&chassis.fsm);
    WorkMode_Init();
    memset(&chassis.ctx, 0, sizeof(chassis.ctx));
    memset(&chassis.detect, 0, sizeof(chassis.detect));
    chassis.ctx.mode = CHASSIS_MODE_DEAD;
    BalanceControl_Init(&chassis.balance);
    LegLengthCtrl_Init(&chassis.leg_ctrl);
    OutputMap_Init();

    /* 恢复/起身子状态机的硬件上下文 (fsm_recovery.c) */
    {
        FsmRecoveryIo rio;
        rio.raw = &chassis.raw;
        rio.estimator = &chassis.estimator;
        rio.ctx = &chassis.ctx;
        rio.detect = &chassis.detect;
        rio.gimbal_yaw_aligned = &chassis.comm.gimbal_yaw_aligned;
        rio.observation = &handover_observation;
        rio.handover = &standup_handover;
        rio.leg_ctrl = &chassis.leg_ctrl;
        rio.balance = &chassis.balance;
        rio.hard_stop = &chassis_hard_stop;
        rio.now_ms = 0U;
        rio.tick = 0U;
        rio.armed = 0U;
        FsmRecovery_Bind(&chassis.fsm.recovery, &rio);
    }
    {
        FsmMatureIo mio;
        mio.raw = &chassis.raw;
        mio.estimator = &chassis.estimator;
        mio.ctx = &chassis.ctx;
        mio.detect = &chassis.detect;
        mio.leg_ctrl = &chassis.leg_ctrl;
        mio.balance = &chassis.balance;
        mio.virtual_input = &chassis.virtual_input;
        mio.handover = &standup_handover;
        mio.observation = &handover_observation;
        mio.hard_stop = &chassis_hard_stop;
        mio.recovery_completed = &chassis.fsm.recovery.completed;
        mio.dbg_v_ground = &chassis_dbg.v_ground;
        mio.dbg_v_body = &chassis_dbg.v_body;
        mio.leg_target_mm = &chassis.comm.manual_leg_target_mm;
        mio.tick = 0U;
        mio.armed = 0U;
        FsmMature_Bind(&chassis.fsm.mature, &mio);
    }
    {
        FsmFlightIo fio;
        fio.raw = &chassis.raw;
        fio.estimator = &chassis.estimator;
        fio.ctx = &chassis.ctx;
        fio.detect = &chassis.detect;
        fio.leg_ctrl = &chassis.leg_ctrl;
        fio.balance = &chassis.balance;
        fio.virtual_input = &chassis.virtual_input;
        fio.tick = 0U;
        fio.armed = 0U;
        FsmFlight_Bind(&chassis.fsm.flight, &fio);
    }
    {
        FsmStepIo sio;
        sio.raw = &chassis.raw;
        sio.estimator = &chassis.estimator;
        sio.ctx = &chassis.ctx;
        sio.detect = &chassis.detect;
        sio.leg_ctrl = &chassis.leg_ctrl;
        sio.balance = &chassis.balance;
        sio.virtual_input = &chassis.virtual_input;
        sio.tick = 0U;
        sio.armed = 0U;
        FsmStep_Bind(&chassis.fsm.step, &sio);
    }
    {
        FsmJumpIo jio;
        jio.raw = &chassis.raw;
        jio.estimator = &chassis.estimator;
        jio.ctx = &chassis.ctx;
        jio.detect = &chassis.detect;
        jio.leg_ctrl = &chassis.leg_ctrl;
        jio.balance = &chassis.balance;
        jio.virtual_input = &chassis.virtual_input;
        jio.tick = 0U;
        jio.armed = 0U;
        FsmJump_Bind(&chassis.fsm.jump, &jio);
    }
    chassis.control_ready = CHASSIS_CONTROL_ENABLE;
}

/* 轮毂电机初始化: 2 个 M3508 (C620), 挂 CAN3 */
static void ChassisWheelMotorsInit(void)
{
    Motor_Init_Config_s cfg = {
        .can_init_config.can_handle = &hcan3,
        .controller_param_init_config = {
            /* 参数来自 ZZU 板端轮毂辨识 rt-wheel-pid-final-20261129:
             * 速度环 Kp=20 Ki=50(右)/100(左) Kd=0.2@10ms -> 0.02@1ms;
             * 我们速度环跑 1kHz (报告 6.2 建议提高速度环改善低速粘滑);
             * 力矩(电流)环 1kHz, Kp=1.0 Ki=200, 积分限幅 = 6 N·m. */
            .speed_PID = { .Kp = 2.5f, .Ki = 25.0f, .Kd = 0.0f, .IntegralLimit = 6.0f, .DeadBand = 0.0f,
                           .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                           .MaxOut = DJI_M3508_NEW_MAX_TORQUE_NM, .MaxOut_ = -DJI_M3508_NEW_MAX_TORQUE_NM },
            .current_PID = { .Kp = 1.0f, .Ki = 200.0f, .Kd = 0.0f, .IntegralLimit = 6.0f,
                             .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                             .MaxOut = DJI_M3508_NEW_MAX_TORQUE_NM, .MaxOut_ = -DJI_M3508_NEW_MAX_TORQUE_NM }
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508,
    };
    uint32_t tx_ids[HUBS_NUMBER] = {2, 1}; /* 0=左轮=C620 ID2, 1=右轮=C620 ID1 */

    for (int i = 0; i < HUBS_NUMBER; i++)
    {
        cfg.can_init_config.tx_id = tx_ids[i];
        chassis.wheel_motors[i] = DJIMotorInit(&cfg);
        if (chassis.wheel_motors[i])
        {
            DJIMotorSetGearbox(chassis.wheel_motors[i], DJI_GEARBOX_NEW);
            /* 左轮反向静摩擦大, 速度积分需要更大 (辨识结论: Ki=100) */
            chassis.wheel_motors[i]->motor_controller.speed_PID.Ki =
                (i == 0) ? 60.0f : 40.0f;
            /* 2026-12-11 新减速箱 + ζ≈0.7 重算速度环 Kp:
             * J_out ≈ 0.006 kg·m² (M3508 转子 ~1.05e-5 × 20.3175² ≈ 4.3e-3
             *          + 轮组 ~1.6e-3), 保持原积分带宽 Ki, Kp = 2ζ√(Ki·J):
             *   左: 2*0.7*√(60*0.006) ≈ 0.84
             *   右: 2*0.7*√(40*0.006) ≈ 0.69
             * 原来 Kp=2.5 在新惯量下是过阻尼/粘滑振荡的来源。 */
            chassis.wheel_motors[i]->motor_controller.speed_PID.Kp =
                (i == 0) ? 0.84f : 0.69f;
            {
                /* Stribeck 摩擦前馈, 参数来自 ZZU 轮毂辨识 (方向已映射到本车):
                 * 左轮: 本车 +速度 = 辨识里的反方向;
                 * 右轮: 本车 +速度 = 辨识里的正方向。
                 * Fs 取实测挣脱力矩 ~0.5 N·m (转子的齿槽力矩与位置有关)。 */
                DJI_FrictionFF_s ff;
                /* 2026-12-24 新减速箱重新台架辨识 (WI,1,0 / WI,1,1, 限幅 2 N·m):
                 * 右轮空载阻力明显大于左轮 (~1.9x), 这是小陀螺两轮速度不一致
                 * 的主因。左轮本车前进 = 辨识负方向, 右轮前进 = 辨识正方向。
                 * 拟合值 (输出轴 N·m / rad/s):
                 *   左 raw+: c=0.086 fs=0.123 ws=0.29 b=0
                 *   左 raw-: c=0.107 fs=0.107 ws=0.50 b=0
                 *   右 raw+: c=0.180 fs=0.292 ws=0.05 b=0.007
                 *   右 raw-: c=0.171 fs=0.171 ws=0.50 b=0.015
                 * 前馈仍乘 0.35 衰减系数 (dji_motor.c), 避免近零速极限环。 */
                if (i == 0)
                {
                    /* dji_motor 的 pos/neg 按原始电机速度符号选取 (左轮正向
                     * 物理上是后退), 这里直接放 raw pos/raw neg 拟合值 */
                    ff.c_pos = 0.0860f; ff.fs_pos = 0.1229f; ff.ws_pos = 0.2922f; ff.b_pos = 0.0007f;
                    ff.c_neg = 0.1067f; ff.fs_neg = 0.1067f; ff.ws_neg = 0.5000f; ff.b_neg = 0.0000f;
                }
                else
                {
                    ff.c_pos = 0.1802f; ff.fs_pos = 0.2915f; ff.ws_pos = 0.0500f; ff.b_pos = 0.0068f;
                    ff.c_neg = 0.1705f; ff.fs_neg = 0.1705f; ff.ws_neg = 0.5000f; ff.b_neg = 0.0148f;
                }
                DJIMotorSetFrictionFF(chassis.wheel_motors[i], &ff);
            }
        }
    }
}

/* 腿关节: 4 个 DM, 挂 CAN1 */
static void ChassisLegMotorsInit(void)
{
    static const uint8_t can_ids[4] = {5, 6, 7, 8};
    static const uint8_t fb_ids[4] = {21, 22, 23, 24};
    static const DM_Motor_Limit_s dm_limits[4] = {
        {3.14159f, 45.0f, 54.0f},
        {3.14159f, 45.0f, 54.0f},
        {12.5f, 45.0f, 54.0f},
        {12.5f, 45.0f, 54.0f},
    };
    const DMMotor_Torque_Config_s torque_cfg = {
        .torque_limit = 30.0f,
        .stopped_speed = 0.05f,
    };
    Motor_Init_Config_s cfg = {
        .can_init_config.can_handle = &hcan1,
        .controller_setting_init_config = {
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
    };

    for (int i = 0; i < 4; i++)
    {
        cfg.can_init_config.tx_id = can_ids[i];
        cfg.can_init_config.rx_id = fb_ids[i];
        chassis.leg_motors[i] = DMMotorInit(&cfg);
        if (chassis.leg_motors[i] == NULL)
            continue;
        DMMotorSetDMType(chassis.leg_motors[i], DM8009);
        DMMotorSetLimits(chassis.leg_motors[i], &dm_limits[i]);
        DMMotorSetTorqueConfig(chassis.leg_motors[i], &torque_cfg);
        DMMotorSetControlMode(chassis.leg_motors[i], DM_CTRL_MIT);
        /* 上电即使能, 零力矩保持(不发位置目标, 不抱轴)。紧急模式(DEAD/estop)
         * 由 MotorSafeHold 进一步失能。 */
        DMMotorSetRef(chassis.leg_motors[i], 0.0f);
        DMMotorEnable(chassis.leg_motors[i]);
    }
}

static void ChassisSuperCapInit(void)
{
    chassis.supercap = SuperCapInit(&hcan3);
    if (chassis.supercap)
    {
        chassis.supercap->TX_Temp.power_target_w = 45;
        chassis.supercap->TX_Temp.referee_power_w = 0;
    }
}



static void MotorSafeHold(void)
{
    int i;
    /* 不论 DEAD / estop / 未 arm, DM 一律保持"使能 + 零力矩"(自由态):
     * 失能(0xFD)会让 DM 停止回帧, 每次关节重新上电都得再清错/握手才能恢复,
     * 表现就是"关节没反馈、腿摆不动"。零力矩使能既保证用手能摆腿, 又保持反馈,
     * 重新上电也会自动进入这个自由态。轮子照常零电流。 */
    for (i = 0; i < HUBS_NUMBER; i++)
        if (chassis.wheel_motors[i])
            DJIMotorStop(chassis.wheel_motors[i]);
    LegSafeHold();
}

/* 只保腿: 轮毂辨识期间轮子由辨识模块控制, 腿仍需保持"使能+零力矩"自由态 */
static void LegSafeHold(void)
{
    int i;
    for (i = 0; i < 4; i++)
        if (chassis.leg_motors[i])
        {
            DMMotorSetRef(chassis.leg_motors[i], 0.0f);
            DMMotorEnable(chassis.leg_motors[i]);
        }
}
/* 起身/恢复启动时清理 LQR 侧状态 (摆角回中会抢输出, 参考缓交要重新锁存) */
static void StandupStartSideEffects(void)
{
    chassis.swing_recover = 0U;
    FsmMature_Reset(&chassis.fsm.mature);
    chassis_dbg.len_max = 0.0f;
    flight_grace_until = HAL_GetTick() + 10000U;
    if (chassis.buzzer != NULL)
        AlarmSetStatus(chassis.buzzer, ALARM_ON);
}

/* 失能时清空所有控制子状态, 保证重新使能时:
 *  - 不残留上一段 recovery/交接/摆腿的进度;
 *  - 不因 standup_handover.started / recovery.completed 残留而误走交接输出;
 *  - 手动腿长目标归零, 避免链路恢复后用陈旧的 LS 目标。 */
static void ChassisClearControlState(void)
{
    FsmMature_Reset(&chassis.fsm.mature);
    FsmRecovery_Enter(&chassis.fsm.recovery, &chassis.ctx);
    FsmJump_Enter(&chassis.fsm.jump, &chassis.ctx);
    FsmFlight_Enter(&chassis.fsm.flight, &chassis.ctx);
    FsmStep_Enter(&chassis.fsm.step, &chassis.ctx, CHASSIS_STEP_ONESTEP);
    StandupHandover_Reset(&standup_handover);
    chassis.comm.manual_leg_target_mm = 0U;
    chassis.swing_recover = 0U;
}



void ChassisGetHostFeedback(Chassis_Host_Feedback_s *out)
{
    ChassisFeedback_GetHost(&chassis, out);
}

/* 轮毂辨识 USB 命令入口 (由 master_process 调用):
 * mode 0=停止, 1=摩擦扫点, 2=速度阶跃; side 0=左 1=右 2=双 */
void ChassisWheelIdentCommand(uint8_t mode, uint8_t side, float amp)
{
    /* 辨识与平衡控制互斥: 已 arm 时拒绝启动, 只允许停止 */
    if (mode != 0U && chassis_balance_arm)
    {
        LOGWARNING("[wheel_ident] armed, refuse to start; B,0 first");
        return;
    }
    switch (mode)
    {
    case 1:
        WheelIdent_StartStribeck(&g_wheel_ident, side);
        break;
    case 2:
        WheelIdent_StartSpeedStep(&g_wheel_ident, side, amp);
        break;
    default:
        WheelIdent_Stop(&g_wheel_ident);
        break;
    }
}


/* 驻车保持: MATURE/RECOVERY 且未 arm。
 * 串联腿零力矩会被自重撑开 (148mm/-5° -> 366mm/-35° 翻过死点), 以进入时的
 * 实测位姿为目标轻力保持; 返回 1 表示本拍成功下发输出。 */

/* 12 章功率限制：在速度指令层输出降额系数 lambda。
 * 只在 MATURE 且姿态正常时限制速度；障碍/恢复阶段保持 lambda=1，优先站稳。 */
static void ChassisPowerLimitUpdate(Chassis_t *c)
{
    PowerLimitInput_t in;
    PowerLimitOutput_t out;
    float p_ref = 0.0f;
    uint8_t buffer_valid = 0U;
    float buffer_energy_j = 0.0f;

    if (c == 0)
        return;
    memset(&in, 0, sizeof(in));
    in.v = c->ctx.state.s_dot;
    in.omega = c->ctx.state.phi_dot;

    if (c->referee != 0 &&
        c->referee->GameRobotState.chassis_power_limit > 0U)
    {
        p_ref = (float)c->referee->GameRobotState.chassis_power_limit;
        buffer_energy_j = (float)c->referee->PowerHeatData.buffer_energy;
        buffer_valid = 1U;
    }
    if (p_ref <= 0.0f && c->comm.cmd.chassis_power_limit > 0U)
        p_ref = (float)c->comm.cmd.chassis_power_limit;
    if (p_ref <= 0.0f)
        p_ref = POWER_LIMIT_DEFAULT_REFEREE_W;

    in.power_limit_w = p_ref;
    in.supercap_energy_pct = c->raw.supercap_energy_pct;
    in.energy_valid = c->raw.supercap_ready ? 1U : 0U;
    in.buffer_energy_j = buffer_energy_j;
    in.buffer_energy_valid = buffer_valid;
    if (c->ctx.work_mode == CHASSIS_WORK_GYRO)
        in.mode = POWER_LIMIT_MODE_GYRO;
    else if (fabsf(c->ctx.command.speed) >
             fabsf(c->ctx.state.s_dot) + 0.05f)
        in.mode = POWER_LIMIT_MODE_ACCEL;
    else
        in.mode = POWER_LIMIT_MODE_NORMAL;
    in.allow_derate = (c->ctx.mode == CHASSIS_MODE_MATURE &&
                       c->detect.fault < FAULT_DANGEROUS &&
                       !c->fsm.estop && !chassis_hard_stop &&
                       chassis_balance_arm) ? 1U : 0U;

    /* RK3568 通信未通/超时/模型错误时，PowerLimit 看门狗自动回退默认占位模型。 */
    PowerLimit_Tick(HAL_GetTick());
    PowerLimit_Step(&in, &out);
    c->ctx.sensor.referee_power_limit = p_ref;
    if (in.allow_derate && out.lambda < 1.0f)
    {
        c->ctx.command.speed *= out.lambda;
        c->ctx.ref.yaw_rate_ref *= out.lambda;
    }
}

void ChassisTask(void)
{
    static uint32_t dwt_cnt = 0;
    static uint32_t tick = 0;
    float dt = DWT_GetDeltaT(&dwt_cnt);
    uint8_t healthy;
    uint8_t dbg_lqr_active = 0U;

    /* 原始调度周期诊断: 钳位前记录, USB 遥测可见 */
    DWT_Ensure();
    chassis_loop_dt_ms = isfinite(dt) ? dt * 1000.0f : -1.0f;
    chassis_loop_count++;
    chassis_cyccnt_snap = DWT->CYCCNT;
    chassis_dwt_us_snap = (uint32_t)DWT_GetTimeline_us();
    chassis_tick_snap = HAL_GetTick();

    if (!isfinite(dt) || dt <= 0.0f || dt > 0.01f)
        dt = 0.001f;

    ChassisComm_Poll(&chassis);
#if CHASSIS_DEBUG_ENABLE
    ChassisDebugUsb_Poll(); /* USB 上位机字节 */
#endif

    {
        static uint8_t last_arm_hs;
        static uint8_t last_estop_state;
        static uint8_t last_zero_force_state;
        uint8_t estop = 0U;
        uint8_t zero_force = 0U;
#if CHASSIS_DEBUG_ENABLE
        estop = ChassisDebugUsb_Estop();
#endif

#if CHASSIS_REQUIRE_GIMBAL_LINK
        /* 实车: 底盘使能源 = 云台板链路。收到过 0x313 且链路新鲜(200ms)、
         * 云台板未发 ZERO_FORCE、无显式急停位时才 arm。台架 (未接入云台板,
         * mode_rx_seen=0) 仍由 USB B,1 控制 chassis_balance_arm。 */
        if (chassis.comm.mode_rx_seen)
        {
            uint32_t age = (uint32_t)(HAL_GetTick() - chassis.comm.cmd_last_ms);
            chassis_balance_arm =
                (age <= 200U &&
                 chassis.comm.cmd.chassis_mode != CHASSIS_ZERO_FORCE &&
                 !chassis.comm.cmd.estop) ? 1U : 0U;
        }
#endif

        /* 使能上升沿: 只清状态/解锁, 不自动起身 (起身/恢复需显式 SD 0->353
         * 或倒地检测)。操作手重新 arm 同时确认安全硬停。 */
        if (chassis_balance_arm && !last_arm_hs)
        {
            chassis_hard_stop = 0U;
            flight_grace_until = HAL_GetTick() + 10000U;
#if CHASSIS_DEBUG_ENABLE
            ChassisDebugLog_OnArm();
#endif
            FsmMature_Reset(&chassis.fsm.mature);
        }
        last_arm_hs = chassis_balance_arm;

        /* 链路/指令急停 (200ms 看门狗)。原来 chassis_cmd_received 是
         * 永不清除的锁存位, 收到过一次 ZERO_FORCE (枚举值 0, 也是默认值)
         * 之后 estop 会永久为 1 -> 状态机永远 DEAD, 实车表现为"跑到一半
         * 突然失能/反复恢复"。 */
        {
            uint32_t age = (uint32_t)(HAL_GetTick() - chassis.comm.cmd_last_ms);
#if CHASSIS_REQUIRE_GIMBAL_LINK
            /* 实车: 云台板模式包失联/从未收到 -> 真急停 DEAD */
            if (age > 200U)
                estop = 1U;
            else if (chassis.comm.mode_rx_seen &&
                     chassis.comm.cmd.chassis_mode == CHASSIS_ZERO_FORCE)
                zero_force = 1U;
#else
            /* 台架: 只在确实收到过包后才按失联急停, 单底盘 USB 调试不受影响 */
            if (chassis.comm.mode_rx_seen && age > 200U)
                estop = 1U;
            else if (chassis.comm.mode_rx_seen && age <= 200U &&
                     chassis.comm.cmd.chassis_mode == CHASSIS_ZERO_FORCE)
                zero_force = 1U;
#endif
        }
        /* 云台板显式急停位 -> 真急停 DEAD */
        if (chassis.comm.cmd.estop)
            estop = 1U;
        /* 安全硬停锁存 -> 强制急停 (FSM 进 DEAD, MotorSafeHold 失能电机) */
        if (chassis_hard_stop)
            estop = 1U;
        FsmCore_RequestEstop(&chassis.fsm, estop);
        FsmCore_RequestZeroForce(&chassis.fsm, zero_force);

        /* 失能/ZERO_FORCE 上升沿: 清空控制子状态。重新使能不会残留上一段
         * recovery/交接进度, 也不会自动回到之前的 recovery。 */
        if ((estop && !last_estop_state) ||
            (zero_force && !last_zero_force_state))
            ChassisClearControlState();
        last_estop_state = estop;
        last_zero_force_state = zero_force;
    }


    /* 1 kHz: 传感器快照 + 估计层 (chassis_estimate.c) */
    ChassisEstimate_Update(&chassis, dt);

    /* 腿摆角硬限位 ±90°: 只针对 Mature (平衡/measure) 阶段, 防止正常平衡
     * 时腿摆到水平以上打到云台/车架。Recovery/ Flight / Step / Jump 本身
     * 有各自动作摆角规划与保护, 超 ±90° 是正常动作范围, 不能在那些阶段
     * 触发硬停 (否则倒地恢复无法翻身/收腿)。只对在线腿反馈判断, 断线由
     * power_ready=0 保持 DEAD, 不拿陈旧角度锁死 hard_stop。 */
    if (chassis.ctx.mode == CHASSIS_MODE_MATURE)
    {
        int li;
        for (li = 0; li < CHASSIS_LEG_NUM; ++li)
        {
            const LegState_t *lg = &chassis.estimator.joints.leg[li];
            if (!chassis.raw.leg_online[li])
                continue;
            if (!isfinite(lg->swing) || fabsf(lg->swing) > 1.5707963f)
            {
                chassis_hard_stop = 1U;
                break;
            }
        }
    }

    /* 大摆角/过死点判据 (chassis_guard.c) */
    ChassisGuard_Update(&chassis);

    /* 200 Hz 检测层 (chassis_detect.c, 内部按 DETECT_PERIOD 分频) */
    ChassisDetect_Update(&chassis, tick);

    /* 离地 KNN (50 Hz): 特征 = 姿态/速度/腿力/轮腿输出/腿长。
     * 模型未训练时 LIFTOFF_KNN_ENABLE=0, 恒返回 0, 不影响现有逻辑。 */
    if (tick >= 20U && (tick % 20U) == 0U)
    {
        float feat[LIFTOFF_KNN_FEATURES];
        feat[0] = chassis.ctx.state.theta_b;
        feat[1] = chassis.ctx.state.theta_b_dot;
        feat[2] = chassis.ctx.state.s_dot;
        feat[3] = chassis.leg_ctrl.force[LEG_SIDE_LEFT];
        feat[4] = chassis.leg_ctrl.force[LEG_SIDE_RIGHT];
        {
            const ChassisVirtualInput_t *u =
                (chassis.ctx.mode == CHASSIS_MODE_RECOVERY)
                    ? &chassis.ctx.input : &chassis.virtual_input;
            feat[5] = u->wheel_torque[0];
            feat[6] = u->wheel_torque[1];
            feat[7] = u->leg_torque[0];
            feat[8] = u->leg_torque[1];
        }
        feat[9] = 0.5f * (chassis.estimator.joints.leg[0].length +
                          chassis.estimator.joints.leg[1].length);
        feat[10] = chassis.estimator.support.force[LEG_SIDE_LEFT];
        feat[11] = chassis.estimator.support.force[LEG_SIDE_RIGHT];
        {
            const float static_leg_load =
                (MODEL_M_LEG_L + MODEL_M_WHEEL + 0.5f * MODEL_M_BODY) * 9.81f;
            const float low =
                LIFTOFF_KNN_SUPPORT_GATE_RATIO * static_leg_load;
            const uint8_t support_low =
                (chassis.estimator.support.valid &&
                 chassis.estimator.support.force[0] < low &&
                 chassis.estimator.support.force[1] < low) ? 1U : 0U;
            if (LiftoffKnn_Detect(feat) && support_low)
            {
                if (liftoff_knn_streak < LIFTOFF_KNN_CONFIRM_SAMPLES)
                    liftoff_knn_streak++;
            }
            else
            {
                liftoff_knn_streak = 0U;
            }
        }
        chassis.detect.liftoff =
            (liftoff_knn_streak >= LIFTOFF_KNN_CONFIRM_SAMPLES) ? 1U : 0U;
    }

    /* 正式 CAN 命令优先；未接入云台板时使用 USB 台架命令。
     * 两条路径都只写原始命令，参考整形/位置积分由 Mature 统一完成。 */
    chassis.ctx.command.speed = chassis.comm.mode_rx_seen ? chassis.comm.cmd.vx : 0.0f;
    chassis.ctx.command.yaw_rate = chassis.comm.mode_rx_seen ? chassis.comm.cmd.wz : 0.0f;
#if CHASSIS_DEBUG_ENABLE
    if (!chassis.comm.mode_rx_seen)
        ChassisDebugUsb_ApplyCommand(&chassis.ctx);
#endif
    WorkMode_Update(&chassis.ctx, chassis.comm.cmd.offset_angle,
                    chassis.ctx.command.yaw_rate, dt);
#if CHASSIS_POWER_LIMIT_ENABLE
    ChassisPowerLimitUpdate(&chassis);
#endif

    /* 电源就绪: 六电机 Daemon 在线 + 现有 IMU 有效性。
     * 掉线容忍时间由各电机 Daemon 负责，不再按 ChassisTask 拍数二次延迟。
     * 重新全部在线后，FsmPower 跨拍检查连续稳定 100 ms，不阻塞等待。 */
    healthy = SensorSnapshot_PowerReady(&chassis.raw);

    /* 时间戳必须每拍更新: 恢复 Enter 在 estimator 无效时也会执行, 若沿用
     * 旧的 now_ms 会把 t0 锁到很久以前, 首次 arm 立刻触发 30 s 超时。 */
    chassis.fsm.recovery.io.now_ms = HAL_GetTick();

    /* 起身/恢复观测: 仅控制使能时更新 (交接承重滤波也在这里) */
    {
        uint8_t ctrl_on = (chassis.control_ready && chassis_balance_arm &&
                           chassis.estimator.valid && !chassis_hard_stop &&
                           !chassis.fsm.estop) ? 1U : 0U;
        if (ctrl_on && (chassis.ctx.mode == CHASSIS_MODE_MATURE ||
                        chassis.ctx.mode == CHASSIS_MODE_RECOVERY))
        {
            int oi;
            for (oi = 0; oi < CHASSIS_LEG_NUM; oi++)
            {
                const LegState_t *lg = &chassis.estimator.joints.leg[oi];
                handover_observation.length[oi] = lg->length;
                handover_observation.swing[oi] = lg->swing;
                handover_observation.swing_rate[oi] = lg->swing_dot;
                handover_observation.support[oi] = chassis.estimator.support.force[oi];
                handover_observation.on_ground[oi] = chassis.detect.on_ground[oi];
            }
            handover_observation.pitch = chassis.ctx.state.theta_b;
            handover_observation.pitch_rate = chassis.ctx.state.theta_b_dot;
            handover_observation.roll = chassis.raw.imu.roll;
            handover_observation.speed = chassis.ctx.state.s_dot;
            handover_observation.support_valid = chassis.estimator.support.valid;
            StandupHandover_Observe(&standup_handover, &handover_observation,
                (0.5f * MODEL_M_BODY + MODEL_M_LEG_L + MODEL_M_WHEEL) * 9.81f, dt);
        }
        FsmCore_SetControlEnabled(&chassis.fsm, ctrl_on, tick, HAL_GetTick());
    }

#if !CHASSIS_STANDUP_IN_RECOVERY
    /* 旧布局 (CHASSIS_STANDUP_IN_RECOVERY=0): 起身留在 MATURE 内,
     * 由 chassis.c 直接启动 fsm_recovery; 故障/接触检测保持原样。 */
    {
        static ChassisMode_e last_mode;
        static uint8_t last_arm;
        if (chassis.ctx.mode == CHASSIS_MODE_MATURE &&
            (last_mode != CHASSIS_MODE_MATURE ||
             (chassis_balance_arm && !last_arm)))
        {
            FsmRecovery_Enter(&chassis.fsm.recovery, &chassis.ctx);
            StandupStartSideEffects();
        }
        last_mode = chassis.ctx.mode;
        last_arm = chassis_balance_arm;
    }
#endif

    /* 起身/启动宽限期内忽略接触检测的腾空判断, 让腿长环先把腿加载起来。
     * 恢复阶段也要一直抑制: 车体压在外界支架上、轮子无负载, 支撑力很低,
     * 接触检测必然误判腾空 (实测会切 FLIGHT -> 超时锁存 DEAD)。
     * 未 arm 时同样抑制: 台架折叠姿态下轮子本来就不承重, 未使能就进 FLIGHT
     * 会让 FSM 停在原子态, 之后的 arm 被忽略, 而且 FLIGHT 的腿矩会直接
     * 把腿往后甩 (2026-12-10 实测: 未 arm 进入 FLIGHT, arm 后 80N 下推 +
     * 腿摆 LQR 打满 ±12N·m, 腿猛向后摆 -> FAULT_DANGEROUS)。 */
    if (!chassis_balance_arm ||
        (chassis.ctx.mode == CHASSIS_MODE_MATURE &&
         (int32_t)(HAL_GetTick() - flight_grace_until) < 0) ||
        chassis.ctx.mode == CHASSIS_MODE_RECOVERY ||
        chassis.fsm.recovery.active || chassis.fsm.recovery_request ||
        (standup_handover.started && standup_handover.alpha < 1.0f))
    {
        chassis.detect.need_flight = 0U;
        chassis.detect.liftoff = 0U;
        liftoff_knn_streak = 0U;
    }

    /* 1 kHz: 状态机。起身 = 倒地恢复, 进入 MATURE、arm 上升沿、
     * 或重新上电后都走同一个 Recovery 子状态机 (fsm_recovery.c)。 */
    {
#if CHASSIS_STANDUP_IN_RECOVERY
        static ChassisMode_e last_mode;
#endif
        chassis.ctx.detect = chassis.detect;
#if CHASSIS_STANDUP_IN_RECOVERY
        /* 重新使能 (arm 上升沿) 不再自动请求起身: 起身/恢复是显式动作
         * (SD 0->353 或倒地 FAULT_FALLEN), 失能后重新使能只恢复 MATURE 平衡,
         * 不自动把车重新拉回 Recovery。 */
#endif
        FsmCore_Step(&chassis.fsm, &chassis.ctx, &chassis.detect, healthy, dt,
                     HAL_GetTick());
#if CHASSIS_STANDUP_IN_RECOVERY
        /* 进入 Recovery: 清 LQR 侧状态, 起身自己管摆角/腿长 */
        if (chassis.ctx.mode == CHASSIS_MODE_RECOVERY &&
            last_mode != CHASSIS_MODE_RECOVERY)
            StandupStartSideEffects();
#else
        /* 旧布局: FSM 不进 RECOVERY, 起身推进在 chassis.c 里直接调用 */
        if (chassis.ctx.mode == CHASSIS_MODE_MATURE &&
            chassis.fsm.recovery.io.armed)
            (void)FsmRecovery_Step(&chassis.fsm.recovery, &chassis.ctx,
                                   &chassis.detect, dt);
#endif
        /* Ozone 观测量 (fsm_recovery 内部维护) */
        chassis_dbg.v_ground = chassis.fsm.recovery.v_ground;
        chassis_dbg.v_body = chassis.fsm.recovery.v_body;
        chassis_dbg.w_l = chassis.fsm.recovery.w_l;
        chassis_dbg.w_r = chassis.fsm.recovery.w_r;
        chassis_dbg.len_max = chassis.fsm.recovery.len_max;
#if CHASSIS_STANDUP_IN_RECOVERY
        last_mode = chassis.ctx.mode;
#endif
    }
    /* MPC 力链路窗口监视：无有效帧/超时立即退化回现有腿长环。
     * 只有有效新鲜帧才临时覆盖腿长环的轴向力输出；否则 leg_ctrl.force
     * 保持 fsm_mature 本拍 LegLengthCtrl_Update 的结果。 */
#if CHASSIS_MPC_FORCE_ENABLE
    MpcForceLink_Update(HAL_GetTick());
    if (MpcForceLink_IsActive() &&
        chassis.ctx.mode == CHASSIS_MODE_MATURE &&
        chassis.control_ready && chassis_balance_arm &&
        chassis.estimator.valid && !chassis_hard_stop &&
        (!standup_handover.started || standup_handover.alpha >= 1.0f))
    {
        float mpc_f[CHASSIS_LEG_NUM];
        if (MpcForceLink_GetForce(mpc_f))
        {
            int mi;
            for (mi = 0; mi < CHASSIS_LEG_NUM; ++mi)
            {
                float th_w = chassis.estimator.joints.leg[mi].swing -
                             chassis.ctx.state.theta_b;
                float c = fmaxf(cosf(th_w), 0.5f);
                float axial_total = mpc_f[mi] / c;
                float act = axial_total - chassis.leg_ctrl.gas_force[mi];
                if (act < -400.0f) act = -400.0f;
                if (act > 650.0f) act = 650.0f;
                chassis.leg_ctrl.force[mi] = act;
                chassis.leg_ctrl.support_trim[mi] = mpc_f[mi];
            }
        }
    }
#endif

    /* 非 MATURE/RECOVERY (急停/异常/断关节) 立即停蜂鸣 */
    if (chassis.ctx.mode != CHASSIS_MODE_MATURE &&
        chassis.ctx.mode != CHASSIS_MODE_RECOVERY && chassis.buzzer != NULL)
        AlarmSetStatus(chassis.buzzer, ALARM_OFF);

    /* Mature 控制: LQR + 腿长 PID + 输出链; 其余模式保持安全 */
    {
        uint8_t safe = 1U;
        if (chassis.control_ready && chassis_balance_arm &&
            chassis.estimator.valid && !chassis_hard_stop &&
            (chassis.ctx.mode == CHASSIS_MODE_MATURE ||
             chassis.ctx.mode == CHASSIS_MODE_RECOVERY ||
             chassis.ctx.mode == CHASSIS_MODE_FLIGHT ||
             chassis.ctx.mode == CHASSIS_MODE_STEP ||
             chassis.ctx.mode == CHASSIS_MODE_JUMP))
        {

            if (chassis.ctx.mode == CHASSIS_MODE_RECOVERY ||
                chassis.fsm.recovery.active)
            {
                /* 恢复/起身: 虚拟输入由 fsm_recovery 在本拍状态机里算好。
                 * TURN_OVER 走关节位置环, 直接下发 active 关节力矩。 */
                if (chassis.fsm.recovery.output_valid &&
                    chassis.fsm.recovery.joint_tau_valid)
                {
                    if (OutputMap_ApplyJointTorque(&chassis.estimator.joints,
                                                   chassis.fsm.recovery.joint_tau,
                                                   chassis.ctx.input.wheel_torque,
                                                   chassis.wheel_motors,
                                                   chassis.leg_motors, 1U) == 0)
                        safe = 0U;
                }
                else if (chassis.fsm.recovery.output_valid &&
#if CHASSIS_RECOVERY_FALL_SEQ
                    OutputMap_ApplyRotary(&chassis.estimator.joints, &chassis.leg_ctrl,
#else
                    OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
#endif
                                    &chassis.ctx.input, chassis.wheel_motors,
                                    chassis.leg_motors, 1U) == 0)
                    safe = 0U;
            }
            else if (chassis.ctx.mode == CHASSIS_MODE_FLIGHT)
            {
                /* Flight: 空中腿摆 LQR + 悬空腿 80N 下推, 实现在 fsm_flight */
                if (chassis.fsm.flight.output_valid &&
                    OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
                                    &chassis.virtual_input, chassis.wheel_motors,
                                    chassis.leg_motors, 1U) == 0)
                    safe = 0U;
            }
            else if (chassis.ctx.mode == CHASSIS_MODE_JUMP)
            {
                /* Jump: PreCompress/Air 走虚拟输入; Jump 开环起跳阶段
                 * 直接下发 active 关节力矩 (叠加 LQR 摆矩与轮矩)。 */
                if (chassis.fsm.jump.output_valid)
                {
                    if (chassis.fsm.jump.joint_tau_valid)
                    {
                        if (OutputMap_ApplyJointTorque(
                                &chassis.estimator.joints,
                                chassis.fsm.jump.joint_tau,
                                chassis.virtual_input.wheel_torque,
                                chassis.wheel_motors,
                                chassis.leg_motors, 1U) == 0)
                            safe = 0U;
                    }
                    else if (OutputMap_Apply(
                                 &chassis.estimator.joints, &chassis.leg_ctrl,
                                 &chassis.virtual_input, chassis.wheel_motors,
                                 chassis.leg_motors, 1U) == 0)
                        safe = 0U;
                }
            }
            else if (chassis.ctx.mode == CHASSIS_MODE_STEP)
            {
                /* 上台阶: 轮矩为零, 摆角 PD + 腿长环, 实现在 fsm_step */
                if (chassis.fsm.step.output_valid &&
                    OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
                                    &chassis.virtual_input, chassis.wheel_motors,
                                    chassis.leg_motors, 1U) == 0)
                    safe = 0U;
            }
            else if (standup_handover.started || chassis.fsm.recovery.completed)
            {
                /* LQR 平衡步在 fsm_mature 状态机里算好虚拟输入 */
                if (chassis.fsm.mature.output_valid &&
                    /* 状态机先切模式、估计器下一拍才切坐标。交接首拍仍用
                     * 当前关节快照的连续角映射，不能外推普通角度多项式。 */
                    (chassis.estimator.rotary_active ? OutputMap_ApplyRotary : OutputMap_Apply)
                                   (&chassis.estimator.joints, &chassis.leg_ctrl,
                                    &chassis.virtual_input, chassis.wheel_motors,
                                    chassis.leg_motors, 1U) == 0)
                {
                    safe = 0U;
                    dbg_lqr_active = 1U;
                }
            }
        }
        /* 台架驻车保持 (未 arm 的待命阶段): 实现在 chassis_debug/, 释放版不编译 */
#if CHASSIS_DEBUG_ENABLE
        {
            /* 台架驻车保持默认关闭: 上电未 arm 时只保持 DM 零力矩自由态,
             * 不产生任何腿长/摆角闭环输出, 等操作手 B,1 再进入 Recovery。
             * 需要静态保持时可在编译宏里打开 CHASSIS_PARK_HOLD_ENABLE。 */
            uint8_t park_active = (CHASSIS_PARK_HOLD_ENABLE &&
                                   chassis.control_ready && !chassis_balance_arm &&
                                   chassis.estimator.valid && !chassis_hard_stop &&
                                   !WheelIdent_IsRunning(&g_wheel_ident) &&
                                   (chassis.ctx.mode == CHASSIS_MODE_MATURE ||
                                    chassis.ctx.mode == CHASSIS_MODE_RECOVERY)) ? 1U : 0U;
            if (ChassisDebugParkHold(&chassis_debug, tick, park_active))
                safe = 0U;
        }
#endif
        /* 台架调试模式: 轮询/输出在 chassis_debug/ (力矩/腿长/髋/轮速/LQR 方向) */
        {
            uint8_t dbg_modes = 0U;
#if CHASSIS_DEBUG_ENABLE
            dbg_modes = ChassisDebug_Poll(&chassis_debug, dt);
#endif

            /* 摆角回中 (实车可达的大摆角/过死点状态):
             * 腿长力置 0, 只用摆角 PD 把腿从当前角度摆回 0°。腿回到有效区
             * (|摆角|<0.7rad 且腿长在 0.13~0.32) 后自动退出。
             * 必须同时满足: 已 arm + 4 腿反馈在线 + 没有调试模式占用输出。 */
            if (chassis.swing_recover && chassis_balance_arm &&
                chassis.ctx.mode == CHASSIS_MODE_MATURE &&
                !chassis.fsm.recovery.active && !chassis_hard_stop &&
                chassis.fsm.estop == 0U &&
                chassis.raw.leg_online[0] && chassis.raw.leg_online[1] &&
                chassis.raw.leg_online[2] && chassis.raw.leg_online[3] &&
                !(dbg_modes & (CHASSIS_DEBUG_MODE_BENCH |
                               CHASSIS_DEBUG_MODE_LEGTEST |
                               CHASSIS_DEBUG_MODE_WHEELSPEED)))
            {
                static ChassisVirtualInput_t u0;
                int i;
                memset(&u0, 0, sizeof(u0));
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    float th = chassis.estimator.joints.leg[i].swing;
                    float thd = chassis.estimator.joints.leg[i].swing_dot;
                    float m;
                    if (!isfinite(th)) th = 0.0f;
                    if (!isfinite(thd)) thd = 0.0f;
                    m = 150.0f * (0.0f - th) - 4.0f * thd;
                    if (m > 12.0f) m = 12.0f;
                    if (m < -12.0f) m = -12.0f;
                    u0.leg_torque[i] = m;
                }
                chassis.leg_ctrl.force[0] = 0.0f;
                chassis.leg_ctrl.force[1] = 0.0f;
                (void)OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
                                      &u0, chassis.wheel_motors, chassis.leg_motors, 1U);
                safe = 0U;
            }

            /* 台架只开气弹簧补偿 (C,1): 不 arm、不跑恢复/平衡/腿长环,
             * 只给左右前关节常值补偿力矩, 其余输出全零. 可以用手摆腿
             * 直接感受补偿方向和大小. */
            if (chassis_gas_comp_only && !chassis_balance_arm &&
                chassis.fsm.estop == 0U &&
                chassis.raw.leg_online[0] && chassis.raw.leg_online[1] &&
                chassis.raw.leg_online[2] && chassis.raw.leg_online[3])
            {
                int i;
                /* 直接给前后四个 DM 写力矩: 左前 ID1=+L, 右前 ID2=-R,
                 * 后关节零. 不经输出映射, 保证测试只含补偿本身. */
                for (i = 0; i < 4; ++i)
                {
                    if (chassis.leg_motors[i] == 0)
                        continue;
                    DMMotorSetRef(chassis.leg_motors[i], 0.0f);
                    DMMotorEnable(chassis.leg_motors[i]);
                }
                if (chassis.leg_motors[0] != 0)
                    DMMotorSetRef(chassis.leg_motors[0], GAS_SPRING_FRONT_TQ_L);
                if (chassis.leg_motors[1] != 0)
                    DMMotorSetRef(chassis.leg_motors[1], -GAS_SPRING_FRONT_TQ_R);
                for (i = 0; i < CHASSIS_WHEEL_NUM; ++i)
                    if (chassis.wheel_motors[i] != 0)
                        DJIMotorStop(chassis.wheel_motors[i]);
                chassis.leg_ctrl.dbg_force[0] = 123.0f;  /* 调试标记 */
                chassis.leg_ctrl.dbg_force[1] = 456.0f;
                safe = 0U;
            }

            if (safe && !(dbg_modes & (CHASSIS_DEBUG_MODE_BENCH |
                                       CHASSIS_DEBUG_MODE_LEGTEST |
                                       CHASSIS_DEBUG_MODE_WHEELSPEED |
                                       CHASSIS_DEBUG_MODE_HIPTEST)))
            {
                if (WheelIdent_IsRunning(&g_wheel_ident))
                    LegSafeHold(); /* 轮子交给辨识, 腿保持零力矩自由 */
                else
                    MotorSafeHold();
            }

#if CHASSIS_DEBUG_ENABLE
            ChassisDebug_Apply(&chassis_debug, dbg_modes, tick);

            /* 台架电机角 PD 保持 (P 指令): 每个电机一个独立通道, 1 kHz
             * 计算, 直接写 DM 力矩参考 (DM 500 Hz 下发). 放在所有输出映射
             * 之后, 覆盖该电机的力矩参考. 可选超时回程目标用于气弹簧慢速释放,
             * 回程到位后继续 PD 保持. 普通命令超时后按 1 s 斜坡卸力.
             * 误差 >0.4 rad 判为滑移, 只留 Kd 阻尼, 避免高 Kp 钟摆. 阈值需
             * 大于宿主端 P 保持的目标角钳位(workspace 扫描 40 N·m 时
             * 0.267 rad), 否则稳态顶到力矩限幅前先被滑移判定切掉 P 项,
             * 形成断崖式卸力. */
            {
                static uint32_t hold_last_seq[4], hold_t0[4], hold_rel_t0[4];
                static float hold_ref[4], hold_last_tau[4];
                static uint8_t hold_ref_set[4], hold_releasing[4];
                uint32_t now = HAL_GetTick();
                uint8_t hi;
                for (hi = 0; hi < 4; ++hi)
                {
                    ChassisHoldCmd_t *hc = &chassis_hold[hi];
                    DMMotorInstance *m = chassis.leg_motors[hi];
                    if (hc->magic != CHASSIS_HOLD_MAGIC || m == 0)
                        continue;
                    if (hc->seq != hold_last_seq[hi])
                    {
                        hold_last_seq[hi] = hc->seq;
                        hold_t0[hi] = now;
                        hold_releasing[hi] = 0U;
                        if (hc->latch)
                            hold_ref_set[hi] = 0U;
                    }
                    if (chassis.fsm.estop != 0U || chassis_hard_stop)
                        continue;
                    {
                        uint32_t tmo = hc->timeout_ms ?
                                       hc->timeout_ms : 1000U;
                        if ((uint32_t)(now - hold_t0[hi]) < tmo)
                        {
                            if (hc->has_target)
                            {
                                hold_ref[hi] = hc->target;
                                hold_ref_set[hi] = 1U;
                            }
                            else if (!hold_ref_set[hi])
                            {
                                hold_ref[hi] = m->measure.position;
                                hold_ref_set[hi] = 1U;
                            }
                            {
                                float err = hold_ref[hi] - m->measure.position;
                                float tau;
                                if (fabsf(err) > 0.4f)
                                    tau = -hc->kd * m->measure.velocity;
                                else
                                    tau = hc->kp * err -
                                          hc->kd * m->measure.velocity;
                                float limit = hc->torque_limit;
                                if (!(limit > 0.0f) || limit > 30.0f) limit = 30.0f;
                                if (tau > limit) tau = limit;
                                if (tau < -limit) tau = -limit;
                                hold_last_tau[hi] = tau;
                                DMMotorSetRef(m, tau);
                                DMMotorEnable(m);
                            }
                        }
                        else if (hold_ref_set[hi] && hc->has_release_target)
                        {
                            float rate = hc->release_rate;
                            float delta = hc->release_target - hold_ref[hi];
                            float err, tau, limit = hc->torque_limit;
                            if (rate > 0.02f) rate = 0.02f;
                            if (delta > rate * 0.001f) delta = rate * 0.001f;
                            if (delta < -rate * 0.001f) delta = -rate * 0.001f;
                            hold_ref[hi] += delta;
                            err = hold_ref[hi] - m->measure.position;
                            tau = hc->kp * err - hc->kd * m->measure.velocity;
                            if (!(limit > 0.0f) || limit > 30.0f) limit = 30.0f;
                            if (tau > limit) tau = limit;
                            if (tau < -limit) tau = -limit;
                            hold_last_tau[hi] = tau;
                            DMMotorSetRef(m, tau);
                            DMMotorEnable(m);
                        }
                        else if (hold_ref_set[hi] && !hold_releasing[hi])
                        {
                            hold_releasing[hi] = 1U;
                            hold_rel_t0[hi] = now;
                        }
                        if (hold_releasing[hi])
                        {
                            uint32_t elapsed = (uint32_t)(now - hold_rel_t0[hi]);
                            if (elapsed < 1000U)
                                DMMotorSetRef(m, hold_last_tau[hi] *
                                     (1.0f - (float)elapsed / 1000.0f));
                            else
                            {
                                hold_releasing[hi] = 0U;
                                hold_ref_set[hi] = 0U;
                                DMMotorSetRef(m, 0.0f);
                            }
                        }
                    }
                }
            }
#else
            (void)dbg_modes;
#endif
        }
    }

#ifdef CHASSIS_BOARD
    /* 底盘板音乐: 离地(Flight 被动腾空 / Jump 空中阶段)时循环播放,
     * 落地或其它模式停止. BuzzerTask 负责实际发声, 这里只更新条件.
     * 云台板也会运行 ChassisTask(未初始化状态恒非 FLIGHT), 若不带板级
     * 宏会每 1ms 把云台板离线音乐 StopMusic 掉, 导致 BuzzerTask 每
     * 10ms 重新从第一个音符播放, 听起来是持续吱吱响. */
    Buzzer_SetMusicWanted(
        (chassis.ctx.mode == CHASSIS_MODE_FLIGHT ||
         (chassis.ctx.mode == CHASSIS_MODE_JUMP &&
          chassis.fsm.jump.phase == FSM_JUMP_AIR)) ? 1U : 0U);
#endif

    /* 1 kHz 轮速统计 + 100 Hz 超电/UI/反馈 (chassis_feedback.c) */
    ChassisFeedback_WheelStats(&chassis, tick);
    ChassisFeedback_Publish(&chassis, tick);

#if CHASSIS_DEBUG_ENABLE
    /* 连续录波: 34 通道采样在 chassis_debug/ 内部组装 */
    ChassisDebugLog_Tick(&chassis_debug, dbg_lqr_active,
                         chassis.fsm.mature.s_ref_valid,
                         chassis_balance_arm, chassis_hard_stop);
#endif /* CHASSIS_DEBUG_ENABLE */

#if !CHASSIS_DEBUG_ENABLE
    (void)dbg_lqr_active; /* 只被录波使用, 关闭调试时不参与编译 */
#endif
    chassis_body_us = (uint32_t)DWT_GetTimeline_us() - chassis_dwt_us_snap;
    tick++;
}
