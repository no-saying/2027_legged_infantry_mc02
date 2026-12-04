/**
 * @file chassis.c
 * @brief 底盘 1 kHz 调度壳
 *
 * 1 kHz: 传感器快照 -> 估计层 -> 状态机
 * 200 Hz: 检测层 (触地/异常/台阶/起跳窗/过坎)
 *
 * 控制层(reference / balance_control / output_map)尚未接入, 当前电机保持
 * 停止/失能; 接入后把 MotorSafeHold() 替换为实际力矩输出。
 */
#include "chassis.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "dmimu.h"
#include "mtf01.h"
#include "message_center.h"
#include "power_switch.h"
#include "referee_task.h"
#include "ins_task.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"
#include "buzzer.h"
#include "CAN_supercap_communication.h"
#include "chassis_power_control.h"

#include "sensor_snapshot.h"
#include "chassis_estimator.h"
#include "contact_detect.h"
#include "fault_detect.h"
#include "step_detect.h"
#include "jump_window.h"
#include "cross_bank.h"
#include "fsm_core.h"
#include "balance_control.h"
#include "leg_length_ctrl.h"
#include "leg_kinematics.h"
#include "leg_geometry.h"
#include "output_map.h"
#include "model_generated.h"
#include <math.h>
#include <string.h>

#define DEG2RAD 0.017453292519943295f
#define DETECT_PERIOD 5U /* 1 kHz / 5 = 200 Hz */

/* 控制层总开关: 0=只跑台架调试, 1=进 MATURE 自动平衡 */
#ifndef CHASSIS_CONTROL_ENABLE
#define CHASSIS_CONTROL_ENABLE 1
#endif
/* LQR 开关: 0 = 只做腿长 200mm + 摆角 0° 保持(调试), 1 = 完成后交给 LQR */
#ifndef CHASSIS_LQR_ENABLE
#define CHASSIS_LQR_ENABLE 1
#endif
/* PDF 11 DrawBack: lmin = 0.10 m, 退出条件 |l - lmin| < 0.05 m。
 * 注意: 本车运动学/动力学辨识范围是 0.125~0.330 m, 0.10 m 已在模型有效
 * 范围之外, 因此"收腿目标"取模型下限 0.125 m; 但退出判据仍按 PDF 用
 * lmin=0.10 (即腿长 < 0.15 m 即满足), 两者不混用。 */
#ifndef LEG_LMIN_PDF
#define LEG_LMIN_PDF 0.100f   /* PDF 的 lmin, 仅用于退出判据 */
#endif
#ifndef LEG_DRAW_MIN
#define LEG_DRAW_MIN 0.125f   /* 实际收腿目标: 模型有效下限 */
#endif
/* 站稳后抬升到的正常工作腿长 (K 表 150~300mm 区间内, 取中间偏下最稳) */
#ifndef LEG_NOMINAL
#define LEG_NOMINAL 0.220f
#endif
/* 稳定后伸腿速率 (m/s) */
#ifndef LEG_RAISE_RATE
#define LEG_RAISE_RATE 0.06f
#endif

/* 起身伸腿开关: 1=按 standup 斜坡把腿伸到有架高度(230mm);
 * 0=台架调试模式, 跳过伸腿, 直接在当前腿长上跑 LQR(腿长环只保持)。
 * 实车伸腿阶段曾出现腿长从 203 冲到 341mm(机械限位)的失控, 先用 0 单独验证
 * 平衡环, 确认 LQR 能站住后再切回 1 调起身。 */
#ifndef CHASSIS_STANDUP_EXTEND
#define CHASSIS_STANDUP_EXTEND 0
#endif

/* 重心前偏补偿量 (m): 暂按 1cm 配平，待整车质心实测确认。
 * 摆角参考 θ_ref = -Δx/l, 与腿长反比, 在平衡阶段实时计算。 */
#ifndef CHASSIS_COM_FWD_BIAS
#define CHASSIS_COM_FWD_BIAS 0.01f
#endif

typedef struct
{
    /* 电机 */
    DJIMotorInstance *wheel_motors[HUBS_NUMBER]; /* 0-左, 1-右 */
    DMMotorInstance *leg_motors[4];              /* ID1..ID4 */

    /* 命令与反馈 */
    Chassis_Ctrl_Cmd_s cmd;
    Chassis_Power_Data_s power_cmd;
    Chassis_Upload_Data_s feedback;
    Gimbal_Upload_Data_s gimbal_feedback;
    chassis_mode_leg leg_mode;
    chassis_peek_mode peek_mode;
    uint8_t supercap_enable;
    uint8_t switch_enable;
    uint8_t feedback_time;
    float hang_height;

    attitude_t *imu_data;
    referee_info_t *referee;
    Referee_Interactive_info_t ui_data;
    SuperCap_s *supercap;
    BuzzzerInstance *buzzer;

#ifdef CHASSIS_BOARD
    Subscriber_t *sub_cmd;
    Subscriber_t *sub_power;
    Publisher_t *pub;
    MTF01_Recv_s *mtf01;
    CANCommInstance *can_comm[4];
    Chassis_Ctrl_Cmd_1s cmd_1;
    Chassis_Ctrl_Cmd_2s cmd_2;
    Chassis_Ctrl_Cmd_3s cmd_3;
    Chassis_Ctrl_Cmd_4s cmd_4;
#endif
#ifdef ONE_BOARD
    Subscriber_t *sub_cmd;
    Subscriber_t *sub_power;
    Publisher_t *pub;
    Subscriber_t *sub_gimbal;
#endif

    /* 估计/检测/状态机 */
    SensorRaw_t raw;
    ChassisEstimator_t estimator;
    ContactDetect_t contact;
    FaultDetect_t fault;
    StepDetect_t step;
    JumpWindow_t jump;
    CrossBank_t bank;
    FsmCore_t fsm;
    ChassisCtx_t ctx;
    Vision_Recv_s *host_cmd;
    ChassisDetect_t detect;
    BalanceControl_t balance;
    LegLengthCtrl_t leg_ctrl;
    ChassisVirtualInput_t virtual_input;
    uint8_t control_ready;
} Chassis_t;

static Chassis_t chassis;
/* 是否收到过底盘命令: 没有云台板/下位机时消息中心一直是 0, 不能当成 ZERO_FORCE */
static uint8_t chassis_cmd_received;

/* 台架单电机力矩调试接口 (定义见 chassis.h, 供 USB 命令 / Ozone 使用) */
ChassisBenchCmd_t chassis_bench;
volatile float chassis_gravity_ff_scale = 0.0f;
/* 台架腿长闭环调试接口 */
ChassisLegTestCmd_t chassis_legtest;
/* 台架轮子速度环调试接口 */
ChassisWheelSpeedTest_t chassis_wheelspeed;
/* 台架 LQR 方向测试 */
ChassisLqrTestCmd_t chassis_lqrtest;
/* 台架髋关节(摆角)闭环调试接口 */
ChassisHipTestCmd_t chassis_hiptest;
/* 主控制平衡使能开关 (USB B,1/B,0) */
volatile uint8_t chassis_balance_arm = 0U; /* 默认关闭(台架安全): 上电不自动起身, 发 B,1 使能 */
/* 起身: B,1 后腿长参考从当前值在 1.5s 内斜坡升到 330mm。
 * 车体搁在 20cm 架上时, 这个动作会把车体顶离架子, 由 LQR 接管平衡。 */
static float standup_start_len[CHASSIS_LEG_NUM];
/* 竖直投影高度 h = l*cosθ: 摆正过程中保持 h0 不变, 抬升阶段 h0 -> 200mm */
static float standup_h0[CHASSIS_LEG_NUM];
static float standup_h_ref[CHASSIS_LEG_NUM];
/* 实际下发的腿长参考 (限速后) */
static float standup_len_ref[CHASSIS_LEG_NUM];
/* 重力前馈缩放: 摆正 0 -> 抬升随斜坡到 1 */
static float standup_ff_scale;
static uint32_t standup_t0;
static uint8_t standup_active;
static uint8_t standup_phase; /* 0=摆正到竖直, 1=竖直后伸长 */
/* 起身/调试阶段轮子跟随摆角的力矩 (N·m, 正值表示前进方向) */
static float standup_wheel_tq;
/* 进 MATURE 后的起飞宽限截止时刻: 期间忽略 need_flight */
static uint32_t flight_grace_until;
/* 髋关节台架: 触发时锁存的腿长参考 + 两个摆角 PID */
static float hiptest_len_ref[CHASSIS_LEG_NUM] = {0.330f, 0.330f};
static float hiptest_m_theta[CHASSIS_LEG_NUM];
static PIDInstance hiptest_pid[CHASSIS_LEG_NUM];
/* 起身阶段的摆角环: 负载是整个车体(惯性/支架摩擦), 增益比台架单腿大 */
static PIDInstance standup_pid[CHASSIS_LEG_NUM];
static uint8_t hiptest_pid_ready;
/* 轮速峰峰值统计 (1kHz 采样, 100ms 窗口) */
static float wheel_spd_min[2] = {1.0e9f, 1.0e9f};
static float wheel_spd_max[2] = {-1.0e9f, -1.0e9f};
static float wheel_ripple[2];

static void ChassisWheelMotorsInit(void);
static void ChassisLegMotorsInit(void);
static void ChassisSuperCapInit(void);
static void ChassisCommInit(void);
static void MergeChassisCommands(void);
static void UpdateUIData(void);
static void MotorSafeHold(void);

void ChassisInit(void)
{
#ifdef CHASSIS_BOARD
    chassis.imu_data = INS_Init();
    chassis.mtf01 = MTF01Init(&huart10, NULL);
    /* TODO: power_switch_init 需要 USARTInstance*, 当前工程传入的是 UART 句柄, 先注释 */
    /* power_switch_init(&huart3, NULL); */
    (void)DMIMU_Init();
    chassis.host_cmd = VisionInit(NULL, NULL); /* USB VCP 调试/控制 */
#endif

    ChassisWheelMotorsInit();
    ChassisLegMotorsInit();
    ChassisSuperCapInit();
    ChassisCommInit();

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

    /* 控制层未接入: 轮子先停, 关节保持失能 */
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

    memset(&chassis.ctx, 0, sizeof(chassis.ctx));
    memset(&chassis.detect, 0, sizeof(chassis.detect));
    chassis.ctx.mode = CHASSIS_MODE_DEAD;
    BalanceControl_Init(&chassis.balance);
    LegLengthCtrl_Init(&chassis.leg_ctrl);
    OutputMap_Init();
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
        /* 上电自动使能, 由 DMMotorControlStep 发 MOTOR_MODE; 零力矩保持 */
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

static void ChassisCommInit(void)
{
#ifdef CHASSIS_BOARD
    CANComm_Init_Config_s comm_conf1 = {
        .can_config = { .can_handle = &hcan2, .tx_id = 0x311, .rx_id = 0x312 },
        .target_struct_len = sizeof(Chassis_Ctrl_Cmd_1s)
    };
    chassis.can_comm[0] = CANCommInit(&comm_conf1);

    CANComm_Init_Config_s comm_conf2 = {
        .can_config = { .can_handle = &hcan2, .tx_id = 0x315, .rx_id = 0x313 },
        .target_struct_len = sizeof(Chassis_Ctrl_Cmd_2s)
    };
    chassis.can_comm[1] = CANCommInit(&comm_conf2);

    CANComm_Init_Config_s comm_conf3 = {
        .can_config = { .can_handle = &hcan2, .tx_id = 0x316, .rx_id = 0x314 },
        .target_struct_len = sizeof(Chassis_Ctrl_Cmd_3s)
    };
    chassis.can_comm[2] = CANCommInit(&comm_conf3);

    CANComm_Init_Config_s comm_conf4 = {
        .can_config = { .can_handle = &hcan2, .tx_id = 0x319, .rx_id = 0x317 },
        .target_struct_len = sizeof(Chassis_Ctrl_Cmd_4s)
    };
    chassis.can_comm[3] = CANCommInit(&comm_conf4);

    chassis.sub_cmd = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis.sub_power = SubRegister("power_cmd", sizeof(Chassis_Power_Data_s));
    chassis.pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif
#ifdef ONE_BOARD
    chassis.sub_cmd = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis.sub_power = SubRegister("power_cmd", sizeof(Chassis_Power_Data_s));
    chassis.pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
    chassis.sub_gimbal = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
#endif
}

static void MergeChassisCommands(void)
{
#ifdef CHASSIS_BOARD
    if (CANCommGet(chassis.can_comm[0], CAN_DATA_MIXED, &chassis.cmd_1))
    {
        chassis.cmd.vx = -chassis.cmd_1.vx;
        chassis.cmd.vy = -chassis.cmd_1.vy;
    }
    if (CANCommGet(chassis.can_comm[1], CAN_DATA_MIXED, &chassis.cmd_2))
    {
        chassis.cmd.wz = chassis.cmd_2.wz;
        chassis.cmd.offset_angle = chassis.cmd_2.offset_angle;
    }
    if (CANCommGet(chassis.can_comm[2], CAN_DATA_MIXED, &chassis.cmd_3))
    {
        chassis_cmd_received = 1U;
        chassis.cmd.chassis_mode = chassis.cmd_3.chassis_mode;
        chassis.supercap_enable = chassis.cmd_3.supercap_enable;
        chassis.peek_mode = chassis.cmd_3.peek_mode;
    }
    if (CANCommGet(chassis.can_comm[3], CAN_DATA_MIXED, &chassis.cmd_4))
    {
        chassis.switch_enable = chassis.cmd_4.leg_switch;
        chassis.leg_mode = chassis.cmd_4.chassis_mode_leg;
        chassis.hang_height = chassis.cmd_4.hang_height;
    }
#endif
}

static void MotorSafeHold(void)
{
    int i;
    for (i = 0; i < HUBS_NUMBER; i++)
        if (chassis.wheel_motors[i])
            DJIMotorStop(chassis.wheel_motors[i]);
    for (i = 0; i < 4; i++)
        if (chassis.leg_motors[i])
        {
            /* 保持使能 + 零力矩, 不要 DMMotorDisable: DM 失能后关节会自由下垂。
             * 中途被失能时这里也会重新使能。 */
            DMMotorSetRef(chassis.leg_motors[i], 0.0f);
            DMMotorEnable(chassis.leg_motors[i]);
        }
}

static void FillContextSensor(void)
{
    int i;
    const JointState_t *j = &chassis.estimator.joints;

    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        chassis.ctx.sensor.leg_len[i] = j->leg[i].length;
        chassis.ctx.sensor.leg_swing[i] = j->leg[i].swing;
        chassis.ctx.sensor.leg_len_dot[i] = j->leg[i].length_dot;
        chassis.ctx.sensor.leg_swing_dot[i] = j->leg[i].swing_dot;
        chassis.ctx.sensor.joint_torque[i][0] = j->leg[i].tau_front;
        chassis.ctx.sensor.joint_torque[i][1] = j->leg[i].tau_rear;
    }
    for (i = 0; i < CHASSIS_WHEEL_NUM; i++)
    {
        chassis.ctx.sensor.wheel_speed[i] = chassis.estimator.odom.forward;
        chassis.ctx.sensor.wheel_current[i] = chassis.raw.wheel_current[i];
    }
    chassis.ctx.sensor.roll = chassis.raw.imu.roll;
    chassis.ctx.sensor.pitch = chassis.raw.imu.pitch;
    chassis.ctx.sensor.yaw = chassis.raw.imu.yaw;
    for (i = 0; i < 3; i++)
    {
        chassis.ctx.sensor.gyro[i] = chassis.raw.imu.gyro[i];
        chassis.ctx.sensor.accel[i] = chassis.raw.imu.accel_b[i];
    }
    chassis.ctx.sensor.imu_valid = chassis.raw.imu.valid;
    chassis.ctx.sensor.bus_voltage = chassis.raw.bus_voltage;
    chassis.ctx.sensor.supercap_energy_pct = chassis.raw.supercap_energy_pct;
    chassis.ctx.sensor.supercap_ready = chassis.raw.supercap_ready;
}

static void UpdateUIData(void)
{
#ifdef CHASSIS_BOARD
    if (chassis.supercap)
    {
        chassis.ui_data.super_cap.buffer_energy =
            (float)chassis.supercap->CAN_SuperCapRXData.SuperCapEnergy;
        chassis.ui_data.super_cap.SuperCapReady =
            (chassis.supercap->CAN_SuperCapRXData.SuperCapReady == READY) ? 1 : 0;
    }
    chassis.ui_data.friction_mode = chassis.cmd_4.chassis_mode_leg;
    chassis.ui_data.height = chassis.cmd_4.hang_height;
    chassis.ui_data.switch_flag = chassis.cmd_4.leg_switch;
    chassis.ui_data.enable_super_cap = chassis.cmd_3.supercap_enable;
    chassis.ui_data.peek_mode = chassis.cmd_3.peek_mode;
    chassis.ui_data.super_cap.chassis_power_mx = chassis.power_cmd.chassis_power_mx;
    chassis.ui_data.Chassis_Power_Data.chassis_power_mx = chassis.power_cmd.chassis_power_mx;
    chassis.ui_data.reverse_flag = chassis.cmd_4.reverse_flag;
    for (uint8_t i = 0; i < 4; i++)
        chassis.ui_data.leg_motor.motor[i] =
            chassis.leg_motors[i] ? chassis.leg_motors[i]->measure.T_Mos : 0.0f;
#endif
}

void ChassisGetHostFeedback(Chassis_Host_Feedback_s *out)
{
    int i;

    if (out == 0)
        return;
    memset(out, 0, sizeof(*out));
    out->now_ms = (uint32_t)DWT_GetTimeline_ms();
    out->mode = (uint8_t)chassis.ctx.mode;
    out->valid = chassis.estimator.valid;
    out->fault = (uint8_t)chassis.detect.fault;
    out->s = chassis.ctx.state.s;
    out->s_dot = chassis.ctx.state.s_dot;
    out->phi = chassis.ctx.state.phi;
    out->phi_dot = chassis.ctx.state.phi_dot;
    /* 显示用 IMU 原始约定(低头为正), 控制状态内部是反向的 */
    out->pitch = chassis.raw.imu.pitch;
    out->pitch_dot = chassis.raw.imu.gyro[1];
    out->roll = chassis.raw.imu.roll;
    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        out->leg_len[i] = chassis.estimator.joints.leg[i].length;
        out->leg_swing[i] = chassis.estimator.joints.leg[i].swing;
        out->leg_len_dot[i] = chassis.estimator.joints.leg[i].length_dot;
        out->leg_swing_dot[i] = chassis.estimator.joints.leg[i].swing_dot;
        out->support[i] = chassis.estimator.support.force[i];
        out->wheel_torque[i] = chassis.virtual_input.wheel_torque[i];
    }
    out->trust = chassis.estimator.trust;
    out->ltr = chassis.estimator.support.ltr;
    out->wheel_speed[0] = chassis.estimator.odom.left;
    out->wheel_speed[1] = chassis.estimator.odom.right;
    for (i = 0; i < CHASSIS_WHEEL_NUM; i++)
    {
        if (chassis.wheel_motors[i] != NULL)
        {
            /* 台架两轮均为新减速箱, 直接常量换算 (避免每拍调用减速比函数) */
            out->wheel_raw_speed[i] =
                chassis.wheel_motors[i]->measure.speed_aps *
                (0.017453292519943295f / DJI_M3508_NEW_RATIO);
        }
        out->wheel_ripple[i] = wheel_ripple[i];
    }
    /* LQR 虚拟输入 [Twl, Twr, Tbl, Tbr] */
    out->lqr_u[0] = chassis.virtual_input.wheel_torque[0];
    out->lqr_u[1] = chassis.virtual_input.wheel_torque[1];
    out->lqr_u[2] = chassis.virtual_input.leg_torque[0];
    out->lqr_u[3] = chassis.virtual_input.leg_torque[1];

    {
        DMIMU_Sample_s dm;
        if (DMIMU_Read(&dm) == 0)
        {
            out->dmimu_online = dm.online;
            out->dmimu_ack_code = dm.ack_code;
            out->dmimu_ack_count = dm.ack_count;
            out->dmimu_accel_count = dm.accel_count;
            out->dmimu_gyro_count = dm.gyro_count;
            out->dmimu_euler_count = dm.euler_count;
            out->dmimu_last_ms = dm.last_ms;
            out->dmimu_error_count = dm.error_count;
            out->dmimu_roll = dm.euler[0] * 0.017453292519943295f;
            out->dmimu_pitch = dm.euler[1] * 0.017453292519943295f;
            out->dmimu_yaw = dm.euler[2] * 0.017453292519943295f;
        }
    }
}

void ChassisTask(void)
{
    static uint32_t dwt_cnt = 0;
    static uint32_t tick = 0;
    float dt = DWT_GetDeltaT(&dwt_cnt);
    uint8_t healthy;

    if (!isfinite(dt) || dt <= 0.0f || dt > 0.01f)
        dt = 0.001f;

#ifdef ONE_BOARD
    if (SubGetMessage(chassis.sub_cmd, &chassis.cmd))
        chassis_cmd_received = 1U;
    SubGetMessage(chassis.sub_power, &chassis.power_cmd);
    SubGetMessage(chassis.sub_gimbal, &chassis.gimbal_feedback);
#endif
#ifdef CHASSIS_BOARD
    if (SubGetMessage(chassis.sub_cmd, &chassis.cmd))
        chassis_cmd_received = 1U;
    SubGetMessage(chassis.sub_power, &chassis.power_cmd);
    MergeChassisCommands();
    if (chassis.cmd_3.ui_init_enable == 1)
        MyUIInit();
#endif

#if defined(CHASSIS_BOARD) || defined(ONE_BOARD)
    VisionProcess();
#endif

    {
        uint8_t estop = (chassis.host_cmd != 0 && chassis.host_cmd->estop) ? 1U : 0U;
        if (chassis_cmd_received && chassis.cmd.chassis_mode == CHASSIS_ZERO_FORCE)
            estop = 1U;
        FsmCore_RequestEstop(&chassis.fsm, estop);
    }

    /* DM-IMU 离线重配置 (内部 500ms 节流) */
    DMIMU_Task();

    /* 1 kHz: 快照 + 估计 */
    SensorSnapshot_Update(&chassis.raw);
    {
        /* airborne 只看状态机是否真的在飞行/跳跃。
         * 不能用接触检测的 need_flight: 台架上车体被托住、腿没有支撑力,
         * 会被误判成腾空, 速度 KF 就会退化成纯加速度积分而漂移。 */
        uint8_t airborne = (chassis.ctx.mode == CHASSIS_MODE_FLIGHT ||
                            chassis.ctx.mode == CHASSIS_MODE_JUMP) ? 1U : 0U;
        ChassisEstimator_Update(&chassis.estimator, &chassis.raw,
                                airborne, dt, &chassis.ctx.state);
    }
    FillContextSensor();

    /* 200 Hz: 检测层 */
    if ((tick % DETECT_PERIOD) == 0U)
    {
        const float ddt = 0.005f;
        float h_chassis;
        uint8_t enable_contact = (chassis.ctx.mode == CHASSIS_MODE_MATURE ||
                                  chassis.ctx.mode == CHASSIS_MODE_FLIGHT ||
                                  chassis.ctx.mode == CHASSIS_MODE_JUMP) ? 1U : 0U;
        float l0 = chassis.estimator.joints.leg[0].length;
        float l1 = chassis.estimator.joints.leg[1].length;
        float t0 = chassis.estimator.joints.leg[0].swing;
        float t1 = chassis.estimator.joints.leg[1].swing;

        h_chassis = 0.5f * (l0 * cosf(t0) + l1 * cosf(t1)) + MODEL_R_WHEEL;

        ContactDetect_Update(&chassis.contact, &chassis.estimator.joints,
                             &chassis.estimator.support, enable_contact,
                             (uint8_t)(chassis.ctx.work_mode == CHASSIS_WORK_GYRO),
                             ddt, &chassis.detect);
        FaultDetect_Update(&chassis.fault, &chassis.ctx.state,
                           &chassis.estimator.joints, &chassis.raw.imu,
                           &chassis.virtual_input,
                           (uint8_t)chassis.ctx.mode, ddt, &chassis.detect);
        StepDetect_Update(&chassis.step, &chassis.ctx.state,
                          &chassis.estimator.joints, 0.0f, h_chassis, 0U,
                          (uint8_t)chassis.ctx.mode, ddt, &chassis.detect);
        JumpWindow_Update(&chassis.jump, 0.0f, chassis.ctx.state.s_dot, 0U, 0U,
                          ddt, &chassis.detect);
        CrossBank_Update(&chassis.bank, &chassis.ctx.state,
                         &chassis.estimator.joints, &chassis.estimator.odom,
                         (uint8_t)chassis.ctx.mode, 0U, ddt, &chassis.detect);
    }

    /* 1 kHz: 状态机 */
    {
        /* healthy 消抖: 单拍 IMU/反馈抖动不应反复复位上电计时器 */
        static uint16_t bad_ticks;
        uint8_t h_raw = (chassis.raw.imu.valid &&
                         chassis.raw.leg_online[0] && chassis.raw.leg_online[1] &&
                         chassis.raw.leg_online[2] && chassis.raw.leg_online[3]) ? 1U : 0U;
        if (h_raw)
            bad_ticks = 0U;
        else if (bad_ticks < 1000U)
            bad_ticks++;
        healthy = (bad_ticks < 20U) ? 1U : 0U;
    }

    /* 起身/启动宽限期内忽略接触检测的腾空判断, 让腿长环先把腿加载起来。
     * 注意 standup_active 期间也要一直抑制: 车体压在外界支架上、轮子无负载,
     * 支撑力很低, 接触检测必然误判腾空 (实测会切 FLIGHT -> 超时锁存 DEAD)。 */
    if ((chassis.ctx.mode == CHASSIS_MODE_MATURE &&
         (int32_t)(HAL_GetTick() - flight_grace_until) < 0) ||
        standup_active || chassis_balance_arm)
        chassis.detect.need_flight = 0U;

    FsmCore_Step(&chassis.fsm, &chassis.ctx, &chassis.detect, healthy, dt);
    chassis.ctx.detect = chassis.detect;

    /* 进入 MATURE (上电/关节重新上电后) 启动起身斜坡。
     * 操作手用关节电源当总开关: 断关节电=急停, 重新上电=自动起身。 */
    {
        static ChassisMode_e last_mode;
        static uint8_t last_arm;
        if (chassis.ctx.mode == CHASSIS_MODE_MATURE &&
            (last_mode != CHASSIS_MODE_MATURE ||
             (chassis_balance_arm && !last_arm)))
        {
            int k;
            for (k = 0; k < CHASSIS_LEG_NUM; k++)
            {
                float l = chassis.estimator.joints.leg[k].length;
                float sw = chassis.estimator.joints.leg[k].swing;
                if (!isfinite(l) || l < LEG_KIN_LEN_MIN || l > LEG_KIN_LEN_MAX)
                    l = 0.25f;
                if (!isfinite(sw))
                    sw = 0.0f;
                standup_start_len[k] = l;
                /* 竖直投影高度 h = l*cosθ, 起身过程中保持不变 */
                standup_h0[k] = l * cosf(sw);
                standup_h_ref[k] = standup_h0[k];
                standup_len_ref[k] = l;
                hiptest_m_theta[k] = 0.0f;
                PIDReset(&hiptest_pid[k]);
                PIDReset(&standup_pid[k]);
                PIDReset(&chassis.leg_ctrl.pid[k]);
            }
            standup_t0 = HAL_GetTick();
#if CHASSIS_STANDUP_EXTEND
            standup_active = 1U;
            standup_phase = 0U; /* 0=先把腿摆到竖直, 1=再竖直伸长 */
            standup_ff_scale = 0.0f;
#else
            /* 台架调试: 不伸腿, 腿长参考锁在当前实测长度, 直接交给 LQR */
            standup_active = 0U;
            standup_phase = 1U;
            standup_ff_scale = 1.0f;
            {
                int kk;
                for (kk = 0; kk < CHASSIS_LEG_NUM; kk++)
                    chassis.ctx.ref.leg_len[kk] = standup_start_len[kk];
            }
#endif
            flight_grace_until = HAL_GetTick() + 10000U;
            /* 起身开始: 蜂鸣器提示 */
            if (chassis.buzzer != NULL)
                AlarmSetStatus(chassis.buzzer, ALARM_ON);
        }
        last_mode = chassis.ctx.mode;
        last_arm = chassis_balance_arm;
    }
    /* 非 MATURE (急停/异常/断关节) 立即停蜂鸣 */
    if (chassis.ctx.mode != CHASSIS_MODE_MATURE && chassis.buzzer != NULL)
        AlarmSetStatus(chassis.buzzer, ALARM_OFF);

    /* USB 主机命令 (无云台板时直接作速度/航向角速度参考) */
    if (chassis.host_cmd != 0 && chassis.ctx.mode == CHASSIS_MODE_MATURE)
    {
        float vx = chassis.host_cmd->v;
        float az = chassis.host_cmd->w;
        chassis.ctx.ref.speed_ref = vx;
        chassis.ctx.ref.yaw_rate_ref = az;
        chassis.ctx.ref.position_ref += vx * dt;
        chassis.ctx.ref.yaw_ref += az * dt;
        while (chassis.ctx.ref.yaw_ref > 3.14159265f)
            chassis.ctx.ref.yaw_ref -= 6.28318531f;
        while (chassis.ctx.ref.yaw_ref < -3.14159265f)
            chassis.ctx.ref.yaw_ref += 6.28318531f;
    }

    /* Mature 控制: LQR + 腿长 PID + 输出链; 其余模式保持安全 */
    {
        uint8_t safe = 1U;
        if (chassis.control_ready && chassis_balance_arm &&
            chassis.estimator.valid &&
            chassis.ctx.mode == CHASSIS_MODE_MATURE)
        {
            float leg_len[CHASSIS_LEG_NUM];
            int i;
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
                leg_len[i] = chassis.estimator.joints.leg[i].length;
            /* 起身: 始终保持竖直投影高度 h = l·cosθ 不变。
             * 1) 摆正: h 保持入口值, 摆角摆到 0°, 腿长按 h/cosθ 自动收短;
             * 2) 抬升: 摆正后把 h 从入口值升到 200mm。
             * 倾斜状态下直接伸腿, 腿力的水平分量会把车体往后推(后倒/后挤)。 */
            if (standup_active)
            {
                uint32_t su_now = HAL_GetTick();
                {
                    int ok = 1;
                    float roll_now = chassis.raw.imu.roll;
                    /* DrawBack (PDF 11): 腿长收到 lmin, 摆角转竖直; 轮子由 LQR
                     * 轮矩撑住车体 (只摆腿不动轮子 -> 车体没有支撑, 必然倒)。 */
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        standup_h_ref[i] = LEG_DRAW_MIN;
                    standup_ff_scale = 1.0f;

                    /* 退出条件 (PDF 11 DrawBack, 六项全成立才交给 LQR):
                     *   |l_i - lmin| < 0.05 m  (lmin=0.10, 两腿都收到位)
                     *   |l_L - l_R| < 0.04 m              (两腿长度一致)
                     *   |θ_l,i| < 15°                     (两腿竖直)
                     *   |θ_b| < 0.45 rad                  (车体俯仰小)
                     *   |γ| < 20°                         (横滚小)
                     */
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        float l = chassis.estimator.joints.leg[i].length;
                        float sw = fabsf(chassis.estimator.joints.leg[i].swing);
                        if (fabsf(l - LEG_LMIN_PDF) > 0.05f) ok = 0;
                        if (sw > 15.0f * 0.017453292519943295f) ok = 0;
                    }
                    if (fabsf(chassis.estimator.joints.leg[0].length -
                              chassis.estimator.joints.leg[1].length) > 0.04f) ok = 0;
                    if (fabsf(chassis.ctx.state.theta_b) > 0.45f) ok = 0;
                    if (!isfinite(roll_now) ||
                        fabsf(roll_now) > 20.0f * 0.017453292519943295f) ok = 0;
                    /* 超时兜底: 8s 还满足不了就放弃, 避免一直卡在起身 */
                    if ((uint32_t)(su_now - standup_t0) > 8000U) ok = 1;

                    if (ok)
                    {
                        standup_active = 0U;
                        chassis.ctx.ref.position_ref = chassis.ctx.state.s;
                        chassis.ctx.ref.speed_ref = 0.0f;
                        chassis.ctx.ref.pitch = chassis.ctx.state.theta_b;
                        chassis.ctx.ref.pitch_dot = chassis.ctx.state.theta_b_dot;
                        for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        {
                            float l = chassis.estimator.joints.leg[i].length;
                            chassis.ctx.ref.leg_swing[i] = chassis.ctx.state.theta_l[i];
                            chassis.ctx.ref.leg_swing_dot[i] = chassis.ctx.state.theta_l_dot[i];
                            standup_h_ref[i] = LEG_DRAW_MIN;
                            if (!isfinite(l) || l < LEG_KIN_LEN_MIN || l > LEG_KIN_LEN_MAX)
                                l = LEG_DRAW_MIN;
                            chassis.ctx.ref.leg_len[i] = l;
                        }
                        if (chassis.buzzer != NULL)
                            AlarmSetStatus(chassis.buzzer, ALARM_OFF);
                    }
                }
            }
            /* 腿长参考 = 竖直投影高度 h / cosθ, 再做限速:
             * 摆角一抖, h/cosθ 会剧烈变化, 参考必须以有限斜率跟随,
             * 否则会被瞬间推到机械限位。上限: 摆正阶段不超过入口腿长,
             * 抬升/保持阶段不超过 210mm。 */
            if (standup_active || !CHASSIS_LQR_ENABLE)
            {
                {
                const float slew = 0.12f * 0.002f; /* 0.12 m/s, 每 2ms 最多 0.24mm */
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    float c = cosf(chassis.estimator.joints.leg[i].swing);
                    float max_ref = 0.240f;
                    float target, ref;
                    if (standup_active && standup_phase == 0U &&
                        standup_start_len[i] < max_ref)
                        max_ref = standup_start_len[i];
                    if (!(c > 0.3f)) c = 0.3f;
                    target = standup_h_ref[i] / c;
                    if (target < LEG_KIN_LEN_MIN) target = LEG_KIN_LEN_MIN;
                    if (target > max_ref) target = max_ref;

                    ref = standup_len_ref[i];
                    if (target > ref + slew) ref += slew;
                    else if (target < ref - slew) ref -= slew;
                    else ref = target;
                    standup_len_ref[i] = ref;
                    chassis.ctx.ref.leg_len[i] = ref;
                }
                }
            }
            /* 重力前馈: 摆正阶段腿不承重 -> 0; 抬升阶段随斜坡 0->1 提供抬升力;
             * 站立保持阶段 1。过冲保护用连续衰减(超参考 0~30mm 线性降到 0),
             * 不能用开关式, 否则前馈通断会激励出低频振荡。 */
            {
                float ff = (standup_active || !CHASSIS_LQR_ENABLE)
                         ? standup_ff_scale : 1.0f;
                /* 过冲保护对 LQR 阶段同样生效: 长腿时(接近全伸)满前馈 80N
                 * 会让腿缓慢外伸 30~40mm 再回收(仿真实测 l=0.32 时冲到 0.358),
                 * 实车会撞机械限位。腿长超过参考就连续衰减前馈把它压住。 */
                if (ff > 0.0f)
                {
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        float over = chassis.estimator.joints.leg[i].length -
                                     chassis.ctx.ref.leg_len[i];
                        if (over > 0.0f)
                        {
                            float sc = 1.0f - over / 0.030f;
                            if (sc < 0.0f) sc = 0.0f;
                            if (sc < ff) ff = sc;
                        }
                    }
                }
                /* 总系数: 架起/腿不承重时由操作手置 0, 避免 80N 前馈把腿顶出去 */
                chassis.leg_ctrl.gravity_scale = ff * chassis_gravity_ff_scale;
            }
            /* 腿长 PID 与 DM 反馈同为 500Hz; 1kHz 调用会让 D 项在两次相同
             * 测量之间跳变, 引起高频振荡 */
            if ((tick % 2U) == 0U)
            {
                float roll_off[CHASSIS_LEG_NUM] = {0.0f, 0.0f};
                float roll = chassis.raw.imu.roll;
                float roll_rate = chassis.raw.imu.gyro[0];
                /* roll 差动调平: 以偏移量叠加到腿长参考, 不改基准参考 */
                if (isfinite(roll) && isfinite(roll_rate))
                {
                    /* roll 权限加大: 差动腿长 ±35mm, 约对应 ±5° 的横滚纠正 */
                    float d = 0.40f * roll + 0.03f * roll_rate;
                    if (d > 0.035f) d = 0.035f;
                    if (d < -0.035f) d = -0.035f;
                    roll_off[LEG_SIDE_LEFT] = -d;
                    roll_off[LEG_SIDE_RIGHT] = +d;
                }
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    LegLengthCtrl_Update(&chassis.leg_ctrl, i,
                                         &chassis.estimator.joints.leg[i],
                                         chassis.ctx.ref.leg_len[i] + roll_off[i],
                                         0.002f);
            }
            if (standup_active || !CHASSIS_LQR_ENABLE)
            {
                /* 起身/调试阶段: 腿长环伸腿 + 摆角保持在 0°(竖直)。
                 * 轮子要跟着摆角一起转: 腿往后摆时轮子往后滚, 否则轮子被
                 * 地面/抱死挡住, 腿根本摆不动。用一个和摆角误差同向的
                 * 小轮矩做跟随(正的 u 为前进, 所以取负号)。
                 * 注意: 必须把 safe 置 0, 否则 MotorSafeHold 会把力矩清零。 */
                ChassisVirtualInput_t u0;
                memset(&u0, 0, sizeof(u0));
                if ((tick % 2U) == 0U)
                {
                    float e_sum = 0.0f;
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        const LegState_t *leg = &chassis.estimator.joints.leg[i];
                        float err = 0.0f - leg->swing;
                        float m_leg = (i == LEG_SIDE_LEFT) ? MODEL_M_LEG_L
                                                           : MODEL_M_LEG_R;
                        float m_theta = PIDCalculateWithDt(&standup_pid[i], 0.0f,
                                                           err, 0.002f);
                        /* 腿自重重力补偿 (悬空条件) */
                        m_theta += (m_leg * LegGeometry_Lb(leg->length) +
                                    MODEL_M_WHEEL * leg->length) * 9.81f *
                                   sinf(leg->swing);
                        /* 库仑摩擦前馈: 起身时车体压在腿上, 摩擦/惯性更大 */
                        if (err > 0.015f)
                            m_theta += 0.8f;
                        else if (err < -0.015f)
                            m_theta -= 0.8f;
                        if (m_theta > 4.0f) m_theta = 4.0f;
                        if (m_theta < -4.0f) m_theta = -4.0f;
                        hiptest_m_theta[i] = m_theta;
                        e_sum += err;
                    }
                    /* 起身阶段轮子不出力: 车体还压在架子上, 轮子无负载,
                     * 给轮矩只会让轮子空转打滑(反而拉高轮速触发异常)。 */
                    (void)e_sum;
                    standup_wheel_tq = 0.0f;
                }
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    u0.leg_torque[i] = hiptest_m_theta[i];
                /* 起身阶段轮子就要做俯仰平衡: 车体一离开外部支撑就是倒立摆,
                 * 实测腿长 178mm 时髋高 251mm 已高于架子, 轮子已承重。
                 * 轮子不出力 -> 车体从离架那一刻起就前倒, 等起身结束再交给
                 * LQR 已经倒了。这里用 LQR 的轮矩(限 ±3N·m)持续纠正俯仰。 */
                {
                    ChassisVirtualInput_t uw;
                    float rx[10];
                    /* 参考: 摆角/俯仰归零, 位置跟随当前 */
                    chassis.ctx.ref.pitch = 0.0f;
                    chassis.ctx.ref.pitch_dot = 0.0f;
                    chassis.ctx.ref.speed_ref = 0.0f;
                    chassis.ctx.ref.position_ref = chassis.ctx.state.s;
                    chassis.ctx.ref.leg_swing[0] = 0.0f;
                    chassis.ctx.ref.leg_swing[1] = 0.0f;
                    chassis.ctx.ref.leg_swing_dot[0] = 0.0f;
                    chassis.ctx.ref.leg_swing_dot[1] = 0.0f;
                    memset(rx, 0, sizeof(rx));
                    if (BalanceControl_Update(&chassis.balance, &chassis.ctx.state,
                                              &chassis.ctx.ref, leg_len, &uw) == 0)
                    {
                        float w0 = uw.wheel_torque[0];
                        float w1 = uw.wheel_torque[1];
                        if (w0 > 3.0f) w0 = 3.0f;
                        if (w0 < -3.0f) w0 = -3.0f;
                        if (w1 > 3.0f) w1 = 3.0f;
                        if (w1 < -3.0f) w1 = -3.0f;
                        u0.wheel_torque[0] = w0;
                        u0.wheel_torque[1] = w1;
                    }
                    else
                    {
                        u0.wheel_torque[0] = 0.0f;
                        u0.wheel_torque[1] = 0.0f;
                    }
                }
                (void)standup_wheel_tq;
                if (OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
                                    &u0, chassis.wheel_motors, chassis.leg_motors,
                                    1U) == 0)
                    safe = 0U;
            }
            else
            {
                /* 平衡位置: 位置参考跟随实际位置(实际重心比模型偏前), 不锁死起点。
                 * 完整 LQR: 轮子 + 腿矩都走 K 表 (模型 A 矩阵 a32/a42 已修正,
                 * 腿矩两行现在对称、方向正确)。 */
                chassis.ctx.ref.position_ref = chassis.ctx.state.s;
                /* 重心偏置补偿: 实际重心比模型偏前 CHASSIS_COM_FWD_BIAS 米。
                 * 髋水平偏移 = l·sinθ, 小角度补偿摆角 Δθ = -Δx/l, 与腿长反比。
                 * 负号 = 腿往前摆(θ<0), 髋后移, 把重心拉回轮轴上方。 */
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    float l = leg_len[i];
                    if (l < 0.15f) l = 0.15f;
                    chassis.ctx.ref.leg_swing[i] = -CHASSIS_COM_FWD_BIAS / l;
                    chassis.ctx.ref.leg_swing_dot[i] = 0.0f;
                }
                /* 站稳后再伸腿: DrawBack 收腿并由轮子撑住、LQR 稳定之后, 才把
                 * 腿长参考以有限速率抬到 LEG_NOMINAL。未稳定时保持当前腿长,
                 * 避免没站稳就伸腿 (伸腿会改变质心高度, 尚未稳定的姿态会直接倒)。 */
                {
                    uint8_t stable =
                        (fabsf(chassis.ctx.state.theta_b) < 0.15f) &&
                        (fabsf(chassis.ctx.state.theta_b_dot) < 0.6f) &&
                        (fabsf(chassis.ctx.state.theta_l[0]) < 0.15f) &&
                        (fabsf(chassis.ctx.state.theta_l[1]) < 0.15f) &&
                        (fabsf(chassis.ctx.state.s_dot) < 0.25f);
                    if (stable)
                    {
                        for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        {
                            float rl = chassis.ctx.ref.leg_len[i] + LEG_RAISE_RATE * dt;
                            if (rl > LEG_NOMINAL) rl = LEG_NOMINAL;
                            chassis.ctx.ref.leg_len[i] = rl;
                        }
                    }
                }
                if (BalanceControl_Update(&chassis.balance, &chassis.ctx.state,
                                          &chassis.ctx.ref, leg_len,
                                          &chassis.virtual_input) == 0)
                {
                    /* 摆角硬约束: 35°~45° 软限, 超过 45° 不允许继续外推 */
                    {
                        const float sw_soft = 0.436332f; /* 25° */
                        const float sw_lim = 0.523599f;  /* 30° */
                        for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        {
                            float sw = chassis.estimator.joints.leg[i].swing;
                            float u2 = chassis.virtual_input.leg_torque[i];
                            float a = fabsf(sw);
                            float s = 1.0f;
                            if (a > sw_soft)
                            {
                                s = (sw_lim - a) / (sw_lim - sw_soft);
                                if (s < 0.0f) s = 0.0f;
                            }
                            if ((sw > 0.0f && u2 > 0.0f) ||
                                (sw < 0.0f && u2 < 0.0f))
                                chassis.virtual_input.leg_torque[i] = u2 * s;
                        }
                    }
                    if (OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
                                        &chassis.virtual_input, chassis.wheel_motors,
                                        chassis.leg_motors, 1U) == 0)
                        safe = 0U;
                }
            }
        }
        /* 台架调试: 力矩(J/W) 或 腿长闭环(H) 激活时跳过 MotorSafeHold, 保持电机使能。 */
        {
            static uint32_t bench_last_seq;
            static uint32_t bench_t0;
            static uint32_t legtest_last_seq;
            static uint32_t legtest_t0;
            static uint32_t wheelspeed_last_seq;
            static uint32_t wheelspeed_t0;
            static uint32_t lqrtest_last_seq;
            static uint32_t lqrtest_t0;
            static uint32_t hiptest_last_seq;
            static uint32_t hiptest_t0;
            uint32_t lqrtest_tmo = chassis_lqrtest.timeout_ms;
            uint8_t lqrtest_active;
            uint32_t dbg_now = HAL_GetTick();
            uint32_t bench_tmo = chassis_bench.timeout_ms;
            uint32_t legtest_tmo = chassis_legtest.timeout_ms;
            uint32_t wheelspeed_tmo = chassis_wheelspeed.timeout_ms;
            uint32_t hiptest_tmo = chassis_hiptest.timeout_ms;
            uint8_t bench_active;
            uint8_t legtest_active;
            uint8_t wheelspeed_active;
            uint8_t hiptest_active;
            int i;

            if (!hiptest_pid_ready)
            {
                PID_Init_Config_s hip_cfg = {
                    .Kp = 20.0f,
                    .Ki = 8.0f,
                    .Kd = 0.3f,
                    .MaxOut = 15.0f,
                    .MaxOut_ = -15.0f,
                    .IntegralLimit = 8.0f,
                    /* 死区内 PID 库会把输出清零, 摆角环必须死区 0, 否则到位后腿会
                     * 掉出死区再被拉回, 形成 0.1° 左右的抖动 */
                    .DeadBand = 0.0f,
                    .Improve = PID_Integral_Limit,
                };
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    PIDInit(&hiptest_pid[i], &hip_cfg);
                {
                    PID_Init_Config_s su_cfg = {
                        /* 起身摆角环必须温和: 它的反作用直接压在车体上,
                         * 而起身阶段轮子不出力(防打滑), 没有东西抵消俯仰反作用。
                         * 实测 Kp=20 时 5° 摆角误差 -> 4.4N·m, 车体直接往前倒。 */
                        .Kp = 6.0f,
                        .Ki = 2.0f,
                        .Kd = 0.3f,
                        .MaxOut = 4.0f,
                        .MaxOut_ = -4.0f,
                        .IntegralLimit = 2.0f,
                        .DeadBand = 0.0f,
                        .Improve = PID_Integral_Limit,
                    };
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        PIDInit(&standup_pid[i], &su_cfg);
                }
                hiptest_pid_ready = 1U;
            }

            if (chassis_bench.magic == CHASSIS_BENCH_MAGIC &&
                chassis_bench.seq != bench_last_seq)
            {
                bench_last_seq = chassis_bench.seq;
                bench_t0 = dbg_now;
            }
            if (bench_tmo == 0U || bench_tmo > 1000U)
                bench_tmo = 200U;
            bench_active = (chassis_bench.magic == CHASSIS_BENCH_MAGIC &&
                            bench_last_seq != 0U &&
                            chassis.fsm.estop == 0U &&
                            (uint32_t)(dbg_now - bench_t0) < bench_tmo);

            if (chassis_legtest.magic == CHASSIS_LEGTEST_MAGIC &&
                chassis_legtest.seq != legtest_last_seq)
            {
                legtest_last_seq = chassis_legtest.seq;
                legtest_t0 = dbg_now;
            }
            /* timeout_ms==0 表示持续保持腿长, 直到急停(E,1)或再次发 H */
            if (legtest_tmo > 60000U)
                legtest_tmo = 1000U;
            legtest_active = (chassis_legtest.magic == CHASSIS_LEGTEST_MAGIC &&
                              legtest_last_seq != 0U &&
                              chassis.fsm.estop == 0U &&
                              (legtest_tmo == 0U ||
                               (uint32_t)(dbg_now - legtest_t0) < legtest_tmo));

            if (chassis_hiptest.magic == CHASSIS_HIPTEST_MAGIC &&
                chassis_hiptest.seq != hiptest_last_seq)
            {
                hiptest_last_seq = chassis_hiptest.seq;
                hiptest_t0 = dbg_now;
                /* 触发瞬间锁存实测腿长, 摆角环只转不改腿长 */
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    float l = chassis.estimator.joints.leg[i].length;
                    if (!isfinite(l) || l < 0.20f || l > 0.34f)
                        l = 0.330f;
                    if (l < LEG_KIN_LEN_MIN) l = LEG_KIN_LEN_MIN;
                    if (l > LEG_KIN_LEN_MAX) l = LEG_KIN_LEN_MAX;
                    hiptest_len_ref[i] = l;
                    hiptest_m_theta[i] = 0.0f;
                    PIDReset(&hiptest_pid[i]);
                }
            }
            if (hiptest_tmo == 0U || hiptest_tmo > 10000U)
                hiptest_tmo = 2000U;
            hiptest_active = (chassis_hiptest.magic == CHASSIS_HIPTEST_MAGIC &&
                              hiptest_last_seq != 0U &&
                              chassis.fsm.estop == 0U &&
                              chassis.raw.leg_online[0] && chassis.raw.leg_online[1] &&
                              chassis.raw.leg_online[2] && chassis.raw.leg_online[3] &&
                              (uint32_t)(dbg_now - hiptest_t0) < hiptest_tmo);

            if (chassis_wheelspeed.magic == CHASSIS_WHEELSPEED_MAGIC &&
                chassis_wheelspeed.seq != wheelspeed_last_seq)
            {
                wheelspeed_last_seq = chassis_wheelspeed.seq;
                wheelspeed_t0 = dbg_now;
            }
            if (chassis_lqrtest.magic == CHASSIS_LQRTEST_MAGIC &&
                chassis_lqrtest.seq != lqrtest_last_seq)
            {
                lqrtest_last_seq = chassis_lqrtest.seq;
                lqrtest_t0 = dbg_now;
            }
            if (lqrtest_tmo == 0U || lqrtest_tmo > 5000U)
                lqrtest_tmo = 2000U;
            lqrtest_active = (chassis_lqrtest.magic == CHASSIS_LQRTEST_MAGIC &&
                              lqrtest_last_seq != 0U &&
                              chassis.fsm.estop == 0U &&
                              (uint32_t)(dbg_now - lqrtest_t0) < lqrtest_tmo);

            if (wheelspeed_tmo == 0U || wheelspeed_tmo > 10000U)
                wheelspeed_tmo = 2000U;
            wheelspeed_active = (chassis_wheelspeed.magic == CHASSIS_WHEELSPEED_MAGIC &&
                                 wheelspeed_last_seq != 0U &&
                                 chassis.fsm.estop == 0U &&
                                 (uint32_t)(dbg_now - wheelspeed_t0) < wheelspeed_tmo);

            if (safe && !bench_active && !legtest_active && !wheelspeed_active &&
                !hiptest_active)
                MotorSafeHold();

            if (bench_active)
            {
                for (i = 0; i < 2; i++)
                {
                    float tq = chassis_bench.wheel[i];
                    if (chassis.wheel_motors[i] != NULL && isfinite(tq) && tq != 0.0f)
                    {
                        if (tq > 2.0f) tq = 2.0f;
                        if (tq < -2.0f) tq = -2.0f;
                        DJIMotorSetTorque(chassis.wheel_motors[i], tq);
                    }
                }
                for (i = 0; i < 4; i++)
                {
                    float tq = chassis_bench.leg[i];
                    DMMotorInstance *m = chassis.leg_motors[i];
                    if (m != NULL && isfinite(tq) && tq != 0.0f)
                    {
                        if (tq > 10.0f) tq = 10.0f;
                        if (tq < -10.0f) tq = -10.0f;
                        m->motor_settings.outer_loop_type = OPEN_LOOP;
                        m->motor_settings.close_loop_type = OPEN_LOOP;
                        DMMotorSetRef(m, tq);
                        DMMotorEnable(m);
                    }
                }
            }

            if (legtest_active && !hiptest_active)
            {
                /* 腿长闭环: LegLengthCtrl -> F_l -> OutputMap(J^T/A^T) -> DM 力矩,
                 * 轮子禁用(wheel_torque=0)。架空时去掉重力前馈, 否则 80N 支撑力
                 * 会把腿顶到最大/摆动。
                 * DM 反馈/控制为 500Hz(2ms), 腿长 PID 必须同频, 否则 D 项在
                 * 两次相同测量值之间跳变引起高频振荡。 */
                ChassisVirtualInput_t u;
                {
                    /* 前馈受总开关控制, 且带过冲保护:
                     * 按两腿"平均超参考量"统一衰减, 左右用同一个系数 —— 若按单腿
                     * 各自衰减, 两腿超量不同会导致左右推力不等, 车体侧偏。
                     * 超过参考 0~25mm 时前馈线性从 1 降到 0, 防止顶过。 */
                    float ff = chassis_gravity_ff_scale;
                    float over = 0.0f;
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        over += chassis.estimator.joints.leg[i].length -
                                chassis_legtest.leg_len[i];
                    over *= 0.5f;
                    if (over > 0.0f)
                    {
                        float sc = 1.0f - over / 0.025f;
                        if (sc < 0.0f) sc = 0.0f;
                        ff *= sc;
                    }
                    if (ff < 0.0f) ff = 0.0f;
                    chassis.leg_ctrl.gravity_scale = ff;
                }
                if ((tick % 2U) == 0U)
                {
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        LegLengthCtrl_Update(&chassis.leg_ctrl, i,
                                             &chassis.estimator.joints.leg[i],
                                             chassis_legtest.leg_len[i], 0.002f);
                    }
                }
                memset(&u, 0, sizeof(u));
                OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl, &u,
                                chassis.wheel_motors, chassis.leg_motors, 1U);
            }
            else if (!hiptest_active)
            {
                chassis.leg_ctrl.gravity_scale = chassis_gravity_ff_scale;
            }

            if (hiptest_active)
            {
                /* 髋关节(摆角)闭环: 锁存腿长由 LegLengthCtrl 保持, 摆角 PID
                 * 输出 M_theta, 两者合成 [F_l, M_theta] 经 J^T 下发。
                 * 竖直 = 0°, 正 = 腿向后摆 (PDF 8.1)。
                 * 正 M_theta = 向后摆, 与估计器一致 (之前"动反了"是重力前馈顶腿, 非方向)。 */
                ChassisVirtualInput_t u;
                /* 重力前馈必须开: 车体压在腿上时需要 ~80N 支撑力。若关掉(原为
                 * 架空测试设计), 摆角力矩经雅可比耦合会把腿顶出去 —— 实测
                 * hiptest 下腿长 0.7s 内从 136mm 冲到 310mm。 */
                chassis.leg_ctrl.gravity_scale = chassis_gravity_ff_scale;
                memset(&u, 0, sizeof(u));
                if ((tick % 2U) == 0U)
                {
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        float err, l, scale;
                        LegLengthCtrl_Update(&chassis.leg_ctrl, i,
                                             &chassis.estimator.joints.leg[i],
                                             hiptest_len_ref[i], 0.002f);
                        err = chassis_hiptest.swing_deg[i] * DEG2RAD -
                              chassis.estimator.joints.leg[i].swing;
                        while (err > 3.14159265f) err -= 6.28318531f;
                        while (err < -3.14159265f) err += 6.28318531f;

                        /* 腿长拟合范围(167~330)交给腿长环拉回, 不在摆角这里误杀;
                         * 只有超出机械安全范围(150/350mm)才关摆角力矩, 防止到机构
                         * 硬限位后雅可比奇异导致振荡 */
                        l = chassis.estimator.joints.leg[i].length;
                        scale = (l > 0.150f && l < 0.350f) ? 1.0f : 0.0f;

                        {
                            /* 库仑摩擦前馈: 静态摩擦大, 纯 P/I 会造成爬行/两段式转动。
                             * 按误差方向加一个固定力矩, 误差进入死区后撤掉。 */
                            float swing = chassis.estimator.joints.leg[i].swing;
                            float m_leg = (i == LEG_SIDE_LEFT) ? MODEL_M_LEG_L
                                                               : MODEL_M_LEG_R;
                            float m_theta =
                                PIDCalculateWithDt(&hiptest_pid[i], 0.0f, err, 0.002f);

                            /* 腿悬空时的自重重力补偿 (台架与辨识条件一致):
                             * τ_g = -(m_leg·l_b + m_wheel·l)·g·sinθ, 前馈取反抵消 */
                            m_theta += (m_leg * LegGeometry_Lb(l) + MODEL_M_WHEEL * l) *
                                       9.81f * sinf(swing);

                            if (err > 0.01f)
                                m_theta += 1.5f;
                            else if (err < -0.01f)
                                m_theta -= 1.5f;
                            if (m_theta > 6.0f) m_theta = 6.0f;
                            if (m_theta < -6.0f) m_theta = -6.0f;
                            hiptest_m_theta[i] = m_theta * scale;
                        }
                    }
                }
                /* 500Hz 计算, 1kHz 下发: 奇数拍保持上一拍力矩, 避免通断抖动 */
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    u.leg_torque[i] = hiptest_m_theta[i];
                OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl, &u,
                                chassis.wheel_motors, chassis.leg_motors, 1U);
            }

            if (lqrtest_active)
            {
                /* 台架 LQR 方向测试: 只计算, 不下发力矩 (电机保持安全停), 结果看
                 * chassis.balance.u[4] 或 VOFA 第 23~26 通道。 */
                ChassisVirtualInput_t u;
                float leg_len[CHASSIS_LEG_NUM];
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    leg_len[i] = chassis.estimator.joints.leg[i].length;

                chassis.ctx.ref.pitch = chassis_lqrtest.pitch_ref_deg * 0.017453292519943295f;
                chassis.ctx.ref.pitch_dot = 0.0f;
                /* 摆角参考按 PDF 约定: 腿竖直时为 0°。 */
                chassis.ctx.ref.leg_swing[0] = chassis_lqrtest.swing_ref_deg * 0.017453292519943295f;
                chassis.ctx.ref.leg_swing[1] = chassis_lqrtest.swing_ref_deg * 0.017453292519943295f;
                chassis.ctx.ref.leg_swing_dot[0] = 0.0f;
                chassis.ctx.ref.leg_swing_dot[1] = 0.0f;
                chassis.ctx.ref.speed_ref = 0.0f;
                chassis.ctx.ref.position_ref = chassis.ctx.state.s;
                chassis.ctx.ref.gain_mask = 0x3FFU;
                (void)BalanceControl_Update(&chassis.balance, &chassis.ctx.state,
                                            &chassis.ctx.ref, leg_len, &u);
            }

            if (wheelspeed_active)
            {
                /* 轮子速度环: 走 DJI 内部 speed_PID (100Hz 抽帧), 单位输出轴 rad/s。
                 * 力矩环 1kHz 跟踪速度环保持的力矩指令。 */
                for (i = 0; i < 2; i++)
                {
                    if (chassis.wheel_motors[i] != NULL)
                    {
                        float spd = chassis_wheelspeed.speed[i];
                        if (spd > 45.0f) spd = 45.0f;
                        if (spd < -45.0f) spd = -45.0f;
                        DJIMotorSetRef(chassis.wheel_motors[i], spd);
                        DJIMotorEnable(chassis.wheel_motors[i]);
                    }
                }
            }
        }
    }

    /* 1kHz 轮速峰峰值统计 (100ms 窗口), 用于判断真实速度纹波 */
    for (int wi = 0; wi < CHASSIS_WHEEL_NUM; wi++)
    {
        if (chassis.wheel_motors[wi] != NULL)
        {
            float ratio = DJIMotorOutputReductionRatio(chassis.wheel_motors[wi]);
            float spd = chassis.wheel_motors[wi]->measure.speed_aps *
                        0.017453292519943295f / (ratio > 1.0e-3f ? ratio : 1.0f);
            if (spd < wheel_spd_min[wi]) wheel_spd_min[wi] = spd;
            if (spd > wheel_spd_max[wi]) wheel_spd_max[wi] = spd;
        }
    }
    if ((tick % 100U) == 0U)
    {
        for (int wi = 0; wi < CHASSIS_WHEEL_NUM; wi++)
        {
            wheel_ripple[wi] = (wheel_spd_min[wi] < 1.0e8f && wheel_spd_max[wi] > -1.0e8f)
                               ? (wheel_spd_max[wi] - wheel_spd_min[wi]) : 0.0f;
            wheel_spd_min[wi] = 1.0e9f;
            wheel_spd_max[wi] = -1.0e9f;
        }
    }

    /* 100 Hz: 超电/UI/反馈 */
    if ((tick % 10U) == 0U)
    {
        if (chassis.supercap)
        {
            uint16_t target = 45;
            if (chassis.referee)
                target = (uint16_t)chassis.referee->GameRobotState.chassis_power_limit;
            chassis.supercap->TX_Temp.power_target_w = target;
            /* 超电不在线时不要发 0x2C8: 没人 ACK 会把 CAN3 打进 bus-off,
             * 反过来连累同总线的 DM-IMU */
            if (get_supercap_online_state())
                SuperCapSend(chassis.supercap);
        }

        for (uint8_t i = 0; i < HUBS_NUMBER; i++)
        {
            if (chassis.wheel_motors[i])
            {
                chassis.feedback.motor_speed[i] =
                    chassis.wheel_motors[i]->measure.speed_aps / 6.0f;
                chassis.feedback.motor_current[i] =
                    chassis.wheel_motors[i]->measure.real_current;
            }
        }
        chassis.feedback.real_wz = chassis.ctx.state.phi_dot;
        chassis.feedback.chassis_power_limit = 90;
        if (chassis.pub)
            PubPushMessage(chassis.pub, (void *)&chassis.feedback);
        UpdateUIData();
#if defined(CHASSIS_BOARD) || defined(ONE_BOARD)
        VisionSend();
#endif
    }

    tick++;
}
