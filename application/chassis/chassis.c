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
#include "work_mode.h"
#include "chassis_comm.h"
#include "chassis_estimate.h"
#include "chassis_detect.h"
#include "chassis_guard.h"
#include "chassis_feedback.h"

static Chassis_t chassis;

/* ---- 安全硬停 ----
 * 起身超速/超时后置位, 强制 estop(全车失能), 只能由操作手重新 B,1
 * (arm 上升沿) 解除。 */
static uint8_t chassis_hard_stop;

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

/* 台架调试命令全局已移到 chassis_debug/chassis_debug.c (2026-12-10) */
/* 主控制平衡使能开关 (USB B,1/B,0) */
volatile uint8_t chassis_balance_arm = 0U; /* 默认关闭(台架安全): 上电不自动起身, 发 B,1 使能 */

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

static void ChassisWheelMotorsInit(void);
static void ChassisLegMotorsInit(void);
static void ChassisSuperCapInit(void);
static void ChassisCommInit(void);
static void MotorSafeHold(void);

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
    ChassisLegMotorsInit();
    ChassisSuperCapInit();
    ChassisCommInit();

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
        sio.virtual_input = &chassis.virtual_input;
        sio.tick = 0U;
        sio.armed = 0U;
        FsmStep_Bind(&chassis.fsm.step, &sio);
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
            {
                /* Stribeck 摩擦前馈, 参数来自 ZZU 轮毂辨识 (方向已映射到本车):
                 * 左轮: 本车 +速度 = 辨识里的反方向;
                 * 右轮: 本车 +速度 = 辨识里的正方向。
                 * Fs 取实测挣脱力矩 ~0.5 N·m (转子的齿槽力矩与位置有关)。 */
                DJI_FrictionFF_s ff;
                if (i == 0)
                {
                    ff.c_pos = 0.474f; ff.fs_pos = 0.55f; ff.ws_pos = 6.44f; ff.b_pos = 0.0f;
                    ff.c_neg = 0.382f; ff.fs_neg = 0.50f; ff.ws_neg = 6.46f; ff.b_neg = 0.0215f;
                }
                else
                {
                    ff.c_pos = 0.248f; ff.fs_pos = 0.40f; ff.ws_pos = 6.0f;  ff.b_pos = 0.0f;
                    ff.c_neg = 0.424f; ff.fs_neg = 0.55f; ff.ws_neg = 6.0f;  ff.b_neg = 0.0f;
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
        .torque_limit = 40.0f,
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



void ChassisGetHostFeedback(Chassis_Host_Feedback_s *out)
{
    ChassisFeedback_GetHost(&chassis, out);
}


/* 驻车保持: MATURE/RECOVERY 且未 arm。
 * 串联腿零力矩会被自重撑开 (148mm/-5° -> 366mm/-35° 翻过死点), 以进入时的
 * 实测位姿为目标轻力保持; 返回 1 表示本拍成功下发输出。 */

void ChassisTask(void)
{
    static uint32_t dwt_cnt = 0;
    static uint32_t tick = 0;
    float dt = DWT_GetDeltaT(&dwt_cnt);
    uint8_t healthy;
    uint8_t dbg_lqr_active = 0U;
    uint8_t arm_rising = 0U;

    if (!isfinite(dt) || dt <= 0.0f || dt > 0.01f)
        dt = 0.001f;

    ChassisComm_Poll(&chassis);
#if CHASSIS_DEBUG_ENABLE
    ChassisDebugUsb_Poll(); /* USB 上位机字节 */
#endif

    {
        static uint8_t last_arm_hs;
        uint8_t estop = 0U;
#if CHASSIS_DEBUG_ENABLE
        estop = ChassisDebugUsb_Estop();
#endif
        /* 操作手重新发 B,1 (arm 0->1) = 对安全硬停的确认, 解除锁存 */
        if (chassis_balance_arm && !last_arm_hs)
        {
            arm_rising = 1U;
            chassis_hard_stop = 0U;
            flight_grace_until = HAL_GetTick() + 10000U;
#if CHASSIS_DEBUG_ENABLE
            ChassisDebugLog_OnArm();
#endif
            FsmMature_Reset(&chassis.fsm.mature);
        }
        last_arm_hs = chassis_balance_arm;

        /* 指令急停只在指令新鲜时生效 (200ms)。原来 chassis_cmd_received 是
         * 永不清除的锁存位, 收到过一次 ZERO_FORCE (枚举值 0, 也是默认值)
         * 之后 estop 会永久为 1 -> 状态机永远 DEAD, 实车表现为"跑到一半
         * 突然失能/反复恢复"。 */
        {
            uint32_t age = (uint32_t)(HAL_GetTick() - chassis.cmd_last_ms);
            /* 云台板模式包失联 200 ms -> 急停 (只在确实收到过包后生效,
             * 台架单底盘 USB 调试不受影响) */
            if (chassis.mode_rx_seen && age > 200U)
                estop = 1U;
            else if (chassis.cmd.chassis_mode == CHASSIS_ZERO_FORCE && age <= 200U)
                estop = 1U;
        }
        /* 云台板显式急停位 */
        if (chassis.cmd.estop)
            estop = 1U;
        /* 安全硬停锁存 -> 强制急停 (FSM 进 DEAD, MotorSafeHold 失能电机) */
        if (chassis_hard_stop)
            estop = 1U;
        FsmCore_RequestEstop(&chassis.fsm, estop);
    }


    /* 1 kHz: 传感器快照 + 估计层 (chassis_estimate.c) */
    ChassisEstimate_Update(&chassis, dt);

    /* 大摆角/过死点判据 (chassis_guard.c) */
    ChassisGuard_Update(&chassis);

    /* 200 Hz 检测层 (chassis_detect.c, 内部按 DETECT_PERIOD 分频) */
    ChassisDetect_Update(&chassis, tick);

    /* 正式 CAN 命令优先；未接入云台板时使用 USB 台架命令。
     * 两条路径都只写原始命令，参考整形/位置积分由 Mature 统一完成。 */
    chassis.ctx.command.speed = chassis.mode_rx_seen ? chassis.cmd.vx : 0.0f;
    chassis.ctx.command.yaw_rate = chassis.mode_rx_seen ? chassis.cmd.wz : 0.0f;
#if CHASSIS_DEBUG_ENABLE
    if (!chassis.mode_rx_seen)
        ChassisDebugUsb_ApplyCommand(&chassis.ctx);
#endif
    WorkMode_Update(&chassis.ctx, chassis.cmd.offset_angle,
                    chassis.ctx.command.yaw_rate, dt);

    /* 1 kHz: 状态机 */
    {
        /* 上电判据按文档 13.2 检查 IMU 与六个电机; 短暂反馈抖动不应
         * 反复复位 1 s 稳定计时。 */
        static uint16_t bad_ticks;
        uint8_t h_raw = (chassis.raw.imu.valid &&
                         chassis.raw.leg_online[0] && chassis.raw.leg_online[1] &&
                         chassis.raw.leg_online[2] && chassis.raw.leg_online[3] &&
                         chassis.raw.wheel_online[0] && chassis.raw.wheel_online[1])
                            ? 1U : 0U;
        if (h_raw)
            bad_ticks = 0U;
        else if (bad_ticks < 1000U)
            bad_ticks++;
        healthy = (bad_ticks < 20U) ? 1U : 0U;
    }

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
        chassis.detect.need_flight = 0U;

    /* 1 kHz: 状态机。起身 = 倒地恢复, 进入 MATURE、arm 上升沿、
     * 或重新上电后都走同一个 Recovery 子状态机 (fsm_recovery.c)。 */
    {
#if CHASSIS_STANDUP_IN_RECOVERY
        static ChassisMode_e last_mode;
        /* 重新 arm 在本拍仲裁前请求起身，避免先输出一拍旧 LQR。 */
        if (chassis.ctx.mode == CHASSIS_MODE_MATURE && arm_rising)
            FsmCore_RequestRecovery(&chassis.fsm);
#endif
        chassis.ctx.detect = chassis.detect;
#if CHASSIS_STANDUP_IN_RECOVERY
        /* arm 上升沿: 在 Recovery 待命时重新进入恢复, 重置 t0 和入口快照。
         * 否则上电待命超过 STANDUP_TIMEOUT_MS 后第一次 arm 会立刻触发
         * 起身超时硬停 (实测复位后隔几分钟再 arm 必现)。 */
        if (chassis.ctx.mode == CHASSIS_MODE_RECOVERY && arm_rising)
        {
            FsmRecovery_Enter(&chassis.fsm.recovery, &chassis.ctx);
            StandupStartSideEffects();
        }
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
             chassis.ctx.mode == CHASSIS_MODE_STEP))
        {

            if (chassis.ctx.mode == CHASSIS_MODE_RECOVERY ||
                chassis.fsm.recovery.active)
            {
                /* 恢复/起身: 虚拟输入由 fsm_recovery 在本拍状态机里算好 */
                if (chassis.fsm.recovery.output_valid &&
                    OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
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
                    OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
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
            uint8_t park_active = (chassis.control_ready && !chassis_balance_arm &&
                                   chassis.estimator.valid && !chassis_hard_stop &&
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

            if (safe && !(dbg_modes & (CHASSIS_DEBUG_MODE_BENCH |
                                       CHASSIS_DEBUG_MODE_LEGTEST |
                                       CHASSIS_DEBUG_MODE_WHEELSPEED |
                                       CHASSIS_DEBUG_MODE_HIPTEST)))
                MotorSafeHold();

#if CHASSIS_DEBUG_ENABLE
            ChassisDebug_Apply(&chassis_debug, dbg_modes, tick);
#else
            (void)dbg_modes;
#endif
        }
    }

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
    tick++;
}
