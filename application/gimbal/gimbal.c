#include "gimbal.h"
#include "gimbal_internal.h"
#include "robot_def.h"
#include "robot_cmd.h"
#include "dmmotor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "gimbal_config.h"
#include "gimbal_debug.h"
#include "gimbal_control.h"
#include <math.h>
#include <string.h>

/* 云台全局上下文, 与底盘 static Chassis_t chassis 对齐 */
static Gimbal_t gimbal;

void GimbalInit()
{
    memset(&gimbal, 0, sizeof(gimbal));
    GimbalDebug_Init();
    GimbalControl_Init();
    gimbal.imu_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源

    const DMMotor_Torque_Config_s torque_cfg = {
        .torque_limit = CFG_GIMBAL_TORQUE_LIMIT_NM,
        .stopped_speed = 0.05f,
    };

    // YAW DM4310 (CAN ID 0x001 / master 0x011)
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = CFG_GIMBAL_YAW_MOTOR_ID,
            .rx_id = CFG_GIMBAL_YAW_FB_ID,
        },
        .controller_param_init_config = {
            /* DM4310 保守初值 (首次上电/待 LQR 替换):
             * 角度环输入 deg (IMU), 输出 rad/s; 速度环输入 rad/s, 输出 N·m (限幅 torque_limit=10).
             * 原 GM6020 的电流计数增益不能直接沿用, 已整体缩小到安全量级. */
            .angle_PID = {
                .Kp = 6.0f,
                .Ki = 0,
                .Kd = 0.5f,
                .DeadBand = 0.05f,
                .Derivative_LPF_RC = 0.003,
                .Output_LPF_RC = 0.02,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5.0f,
                .MaxOut = 10.0f,
                .MaxOut_ = -10.0f
            },
            .speed_PID = {
                .Kp = 0.5f,
                .Ki = 1.0f,
                .Kd = 0,
                .DeadBand = 0.5f,
                .Output_LPF_RC = 0.005,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_OutputFilter,
                .IntegralLimit = 2.0f,
                .MaxOut = CFG_GIMBAL_TORQUE_LIMIT_NM,
                .MaxOut_ = -CFG_GIMBAL_TORQUE_LIMIT_NM
            },
            .other_angle_feedback_ptr = &gimbal.imu_data->YawTotalAngle,
            .other_speed_feedback_ptr = &gimbal.imu_data->Gyro[2], //&rotate_compensator,
            .speed_feedforward_ptr = NULL
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            //.feedforward_flag = SPEED_FEEDFORWARD,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL
        }};
    // PITCH DM4310 (CAN ID 0x004 / master 0x008)
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = CFG_GIMBAL_PITCH_MOTOR_ID,
            .rx_id = CFG_GIMBAL_PITCH_FB_ID,
        },
        .controller_param_init_config = {
            /* 同 yaw: DM4310 保守初值, 单位 deg→rad/s (角度环) / rad/s→N·m (速度环). */
            .angle_PID = {
                .Kp = 6.0f,
                .Ki = 0,
                .Kd = 0.1f,
                .Derivative_LPF_RC = 0.2,
                .Output_LPF_RC = 0.13,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5.0f,
                .MaxOut = 10.0f,
                .MaxOut_ = -10.0f
            },
            .speed_PID = {
                .Kp = 0.5f,
                .Ki = 1.0f,
                .Kd = 0,
                .DeadBand = 0.5f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2.0f,
                .MaxOut = CFG_GIMBAL_TORQUE_LIMIT_NM,
                .MaxOut_ = -CFG_GIMBAL_TORQUE_LIMIT_NM
            },
            .other_angle_feedback_ptr = &gimbal.imu_data->Pitch,
            /* 俯仰角速度: INS 已统一到车体系 (X 前/Y 左/Z 上), Pitch 绕 body Y,
             * 因此速度环反馈取 Gyro[1] (上板 X/Y 轴在 INS_Task 中已重映射). */
            .other_speed_feedback_ptr = (&gimbal.imu_data->Gyro[1]),
            .speed_feedforward_ptr = &gimbal.speed_forward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .feedforward_flag = SPEED_FEEDFORWARD,
            /* 约定: IMU pitch 低头为正、抬头为负; pitch 电机正力矩抬头(电机
             * 正方向为抬头). 角度环目标直接用 IMU pitch 约定(motor_reverse
             * 不能取反), 内环算出的低头正力矩在输出端取反后驱动电机低头. */
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE
        },
    };
    // DM4310 MIT 模式 (力矩由电机模块按串级 PID 计算), 先零力矩使能
    gimbal.yaw_motor = DMMotorInit(&yaw_config);
    gimbal.pitch_motor = DMMotorInit(&pitch_config);
    if (gimbal.yaw_motor != NULL)
    {
        DMMotorSetDMType(gimbal.yaw_motor, DM4310);
        /* 该 yaw DM4310 在 DM 工具中配置的 PMAX=3.142 rad (其余 VMAX/TMAX 默认),
         * 与协议解码范围一致才能正确换算 measure.position / total_position. */
        const DM_Motor_Limit_s yaw_limits = {
            .p_max = CFG_GIMBAL_YAW_PMAX_RAD,
            .v_max = 30.0f,
            .t_max = 10.0f,
        };
        DMMotorSetLimits(gimbal.yaw_motor, &yaw_limits);
        DMMotorSetTorqueConfig(gimbal.yaw_motor, &torque_cfg);
        DMMotorSetControlMode(gimbal.yaw_motor, DM_CTRL_MIT);
        DMMotorSetRef(gimbal.yaw_motor, 0.0f);
        DMMotorEnable(gimbal.yaw_motor);
    }
    if (gimbal.pitch_motor != NULL)
    {
        DMMotorSetDMType(gimbal.pitch_motor, DM4310);
        DMMotorSetTorqueConfig(gimbal.pitch_motor, &torque_cfg);
        DMMotorSetControlMode(gimbal.pitch_motor, DM_CTRL_MIT);
        DMMotorSetRef(gimbal.pitch_motor, 0.0f);
        DMMotorEnable(gimbal.pitch_motor);
    }
    gimbal.chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
    gimbal.gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal.gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 基座俯仰角速度前馈增益 (档1: 补偿平衡步兵底盘俯仰振荡).
 *
 * 原理: pitch 速度环反馈 Gyro[1] 是云台的"绝对"角速度, 底盘俯仰角速度 ω_b 作为
 * 扰动进入内环. 在速度给定上叠加 +ω_b (即 speed_ref += ω_b) 在代数上等价于把内环
 * 反馈换成"相对角速度" (Gyro[1] - ω_b), 从而把基座角速度从内环误差里消掉, 减小
 * 内环对基座振荡的滞后. 详见 doc/gimbal/云台控制方法及推导.md 第 10 节.
 *
 * 符号需实车核对: 用手前后推车体(云台使能), 若开启前馈后云台世界 Pitch 摆动反而
 * 增大, 说明方向反了, 把本增益取反即可.
 * 近似: 忽略 yaw 云台转角对 pitch 轴的投影 (cos ψ_gimbal ≈ 1) 与底盘 roll. */
#define BASE_PITCH_RATE_FF_GAIN 1.0f

static void change_spd_ford(Gimbal_t *g)
{
    if (g == NULL || g->pitch_motor == NULL || g->imu_data == NULL)
        return;
    if (g->pitch_motor->angle_PID.Err > 0)
        g->speed_forward = g->pitch_motor->angle_PID.Err > 0.5f
            ? (5 * cosf(g->imu_data->Pitch * PI / 360) + 10) : 0;
    else
        g->speed_forward = g->pitch_motor->angle_PID.Err < -0.5f
            ? (5 * cosf(g->imu_data->Pitch * PI / 360) - 10) : 0;

    /* 基座振荡速度前馈: 仅 GYRO 模式叠加. 该模式 pitch 速度环反馈是绝对角速度
     * Gyro[1], 叠加底盘俯仰角速度正是上面的相对角速度等价变换; FREE 模式速度环
     * 反馈是编码器相对角速度, 无需也不应叠加.
     * 符号: 速度环约定低头为正, 底盘 0x311 pitch_rate 约定抬头为正, 故取负. */
    if (g->cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE)
        g->speed_forward -= BASE_PITCH_RATE_FF_GAIN * RobotCMD_GetChassisPitchRate();
}

/* DM4310 反馈位置 rad → 单圈角度 0~360 deg (替代原 GM6020 的 ECD 单圈角,
 * 供 robot_cmd 的 CalcOffsetAngle 用; 对正零点 YAW_CHASSIS_ALIGN_RAD=-0.630rad). */
static float gimbal_yaw_single_round_deg(const Gimbal_t *g)
{
    if (g == NULL || g->yaw_motor == NULL)
        return 0.0f;
    float deg = DMMotorGetUnwrappedPosition(g->yaw_motor) * 57.295779513f;
    deg = fmodf(deg, 360.0f);
    if (deg < 0.0f)
        deg += 360.0f;
    return deg;
}

void GimbalDebug_GetSample(GimbalDebugSample_s *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    const Gimbal_t *g = &gimbal;
    if (g->imu_data != NULL)
    {
        out->imu_yaw_total_deg = g->imu_data->YawTotalAngle;
        out->imu_yaw_deg = g->imu_data->Yaw;
        out->imu_pitch_deg = g->imu_data->Pitch;
        out->imu_roll_deg = g->imu_data->Roll;
        for (uint8_t i = 0; i < 3U; i++)
            out->gyro_rads[i] = g->imu_data->Gyro[i];
    }
    if (g->yaw_motor != NULL)
    {
        out->yaw_pos_rad = DMMotorGetUnwrappedPosition(g->yaw_motor);
        out->yaw_vel_rads = g->yaw_motor->measure.velocity;
        out->yaw_torque_ref_nm = g->yaw_motor->torque_ref;
        out->yaw_torque_out_nm = g->yaw_motor->torque_output;
        out->yaw_speed_ref = g->yaw_motor->speed_ref;
        out->yaw_online = g->yaw_motor->feedback_online;
    }
    if (g->pitch_motor != NULL)
    {
        out->pitch_pos_rad = DMMotorGetUnwrappedPosition(g->pitch_motor);
        out->pitch_vel_rads = g->pitch_motor->measure.velocity;
        out->pitch_torque_ref_nm = g->pitch_motor->torque_ref;
        out->pitch_torque_out_nm = g->pitch_motor->torque_output;
        out->pitch_speed_ref = g->pitch_motor->speed_ref;
        out->pitch_online = g->pitch_motor->feedback_online;
    }
    out->debug_torque_active = GimbalDebug_IsTorqueActive();
}

/* USB GR: 顺序读 yaw/pitch 的 PMAX/VMAX/TMAX (异步寄存器回显) */
static void gimbal_poll_register_dump(void)
{
    static uint8_t active;
    static uint8_t axis;
    static uint8_t rid_idx;
    static uint8_t waiting;
    static uint32_t wait_ms;
    static uint32_t reply_seen;
    static float vals[6];
    static const uint8_t rids[3] = {0x15U, 0x16U, 0x17U};

    if (GimbalDebug_TakeRegisterDumpRequest())
    {
        active = 1U;
        axis = 0U;
        rid_idx = 0U;
        waiting = 0U;
        for (uint8_t i = 0; i < 6U; i++)
            vals[i] = -1.0f;
    }
    if (!active)
        return;
    DMMotorInstance *m = (axis == 0U) ? gimbal.yaw_motor : gimbal.pitch_motor;
    if (m == NULL)
    {
        rid_idx = 3U;
    }
    else if (!waiting)
    {
        DMMotorReadRegister(m, rids[rid_idx]);
        reply_seen = m->register_reply_count;
        wait_ms = HAL_GetTick();
        waiting = 1U;
        return;
    }
    else if (m->register_reply_count != reply_seen)
    {
        float v = 0.0f;
        uint32_t raw = m->register_reply_value;
        memcpy(&v, &raw, sizeof(v));
        vals[axis * 3U + rid_idx] = v;
        waiting = 0U;
        rid_idx++;
    }
    else if ((uint32_t)(HAL_GetTick() - wait_ms) > DM_REGISTER_REPLY_TIMEOUT_MS)
    {
        waiting = 0U;
        rid_idx++;
    }
    else
    {
        return;
    }
    if (rid_idx >= 3U)
    {
        rid_idx = 0U;
        axis++;
        if (axis >= 2U)
        {
            active = 0U;
            GimbalDebug_SetRegisterDump(vals);
        }
    }
}

static float gimbal_wrap_deg180(float angle)
{
    angle = fmodf(angle + 180.0f, 360.0f);
    if (angle < 0.0f)
        angle += 360.0f;
    return angle - 180.0f;
}

/* LQR 计算力矩输出: 传入 body 系力矩 (yaw 逆时针正; pitch 低头正).
 * pitch 电机正方向为抬头, 用 feedback_reverse_flag=REVERSE 在输出端取反. */
static void gimbal_apply_lqr_torque(DMMotorInstance *motor, float body_torque_nm,
                                    uint8_t pitch_axis)
{
    if (motor == NULL)
        return;
    motor->motor_settings.outer_loop_type = OPEN_LOOP;
    motor->motor_settings.close_loop_type = OPEN_LOOP;
    motor->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor->motor_settings.feedback_reverse_flag =
        pitch_axis ? FEEDBACK_DIRECTION_REVERSE : FEEDBACK_DIRECTION_NORMAL;
    DMMotorSetRef(motor, body_torque_nm);
    DMMotorEnable(motor);
}

/* Recovery 保持模式: 直接以电机编码器坐标给力矩, 不经过 IMU/重力前馈.
 * 电机反馈坐标与力矩同向 (feedback_reverse=NORMAL, motor_reverse=NORMAL),
 * 所以 PD 误差正方向 = 电机位置增加方向; pitch 电机正方向 = 抬头. */
static void gimbal_apply_hold_motor_torque(DMMotorInstance *motor, float torque_nm)
{
    if (motor == NULL)
        return;
    motor->motor_settings.outer_loop_type = OPEN_LOOP;
    motor->motor_settings.close_loop_type = OPEN_LOOP;
    motor->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor->motor_settings.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL;
    DMMotorSetRef(motor, torque_nm);
    DMMotorEnable(motor);
}

static float gimbal_wrap_rad_pi(float a)
{
    while (a > 3.14159265f) a -= 6.28318531f;
    while (a < -3.14159265f) a += 6.28318531f;
    return a;
}

static float gimbal_hold_torque(float pos_rad, float vel_rads, float target_rad,
                                uint8_t wrap, float J, float B, float Fc)
{
    float err = target_rad - pos_rad;
    if (wrap) err = gimbal_wrap_rad_pi(err);
    float accel = CFG_GIMBAL_RECOVERY_KP * err -
                  CFG_GIMBAL_RECOVERY_KD * vel_rads;
    float tau = J * accel + B * vel_rads +
                Fc * tanhf(vel_rads / 0.25f);
    if (!isfinite(tau)) return 0.0f;
    if (tau > CFG_GIMBAL_RECOVERY_TORQUE_LIMIT_NM)
        tau = CFG_GIMBAL_RECOVERY_TORQUE_LIMIT_NM;
    if (tau < -CFG_GIMBAL_RECOVERY_TORQUE_LIMIT_NM)
        tau = -CFG_GIMBAL_RECOVERY_TORQUE_LIMIT_NM;
    return tau;
}

#define GIMBAL_RECOVERY_YAW_TOL_RAD     0.06f  /* ~3.4°, 与 YawFront 5° 门限留余量 */
#define GIMBAL_RECOVERY_YAW_STALL_VEL   0.08f  /* rad/s: 低于此速度且误差未收敛判堵转 */
#define GIMBAL_RECOVERY_YAW_STALL_S     0.60f  /* 堵转多久后换目标/方向重试 */

static void gimbal_recovery_hold_step(Gimbal_t *g)
{
    if (g == NULL || g->yaw_motor == NULL || g->pitch_motor == NULL)
        return;
    if (!g->recovery_hold_valid)
    {
        if (!g->yaw_motor->feedback_online || !g->pitch_motor->feedback_online)
            return;
        float ypos = DMMotorGetUnwrappedPosition(g->yaw_motor);
        float ppos = DMMotorGetUnwrappedPosition(g->pitch_motor);
        if (!isfinite(ypos) || !isfinite(ppos))
            return;
        /* yaw 相对底盘角 = 电机单圈角 - 对齐角; 以 total_position 为连续
         * 轨迹跟踪基准, 允许顺/逆两个方向旋转, 堵转时可以换另一个角度/方向。 */
        float rel0 = gimbal_wrap_rad_pi(ypos - YAW_CHASSIS_ALIGN_RAD);
        g->recovery_yaw_rel0 = rel0;
        g->recovery_yaw_total0 = g->yaw_motor->measure.total_position;
        /* 候选角度 0 / +180° / -180°, 按距当前角度的连续距离排序 */
        float cands[3] = {0.0f, 3.14159265f, -3.14159265f};
        for (int a = 0; a < 3; ++a)
            for (int b = a + 1; b < 3; ++b)
            {
                float da = fabsf(cands[a] - rel0);
                float db = fabsf(cands[b] - rel0);
                if (db < da)
                {
                    float t = cands[a]; cands[a] = cands[b]; cands[b] = t;
                }
            }
        for (int i = 0; i < 3; ++i)
            g->recovery_yaw_candidates[i] = cands[i];
        g->recovery_yaw_candidate = 0U;
        g->recovery_yaw_target_rel = cands[0];
        g->recovery_yaw_reached = 0U;
        g->recovery_yaw_stall_s = 0.0f;
        /* pitch 保持进入 Recovery 时的电机位置 (total_position 连续) */
        g->recovery_pitch_target_rad = g->pitch_motor->measure.total_position;
        g->recovery_last_ms = HAL_GetTick();
        g->recovery_hold_valid = 1U;
    }
    if (!g->yaw_motor->feedback_online || !g->pitch_motor->feedback_online)
    {
        DMMotorStop(g->yaw_motor);
        DMMotorStop(g->pitch_motor);
        return;
    }
    uint32_t now = HAL_GetTick();
    float dt = (float)(uint32_t)(now - g->recovery_last_ms) * 0.001f;
    if (!(dt > 0.0f) || dt > 0.1f) dt = 0.005f;
    g->recovery_last_ms = now;

    float yrel = g->recovery_yaw_rel0 +
                 (g->yaw_motor->measure.total_position -
                  g->recovery_yaw_total0);
    {
        float err = g->recovery_yaw_target_rel - yrel;
        float vel = g->yaw_motor->measure.velocity;
        /* 到位锁存: 一旦进入位置容差, 之后只保持该目标,
         * 不再因速度低/静摩擦误差误判堵转而切换方向或角度。 */
        if (!g->recovery_yaw_reached &&
            fabsf(err) <= GIMBAL_RECOVERY_YAW_TOL_RAD)
        {
            g->recovery_yaw_reached = 1U;
            g->recovery_yaw_stall_s = 0.0f;
        }
        if (!g->recovery_yaw_reached)
        {
            if (fabsf(err) > GIMBAL_RECOVERY_YAW_TOL_RAD &&
                fabsf(vel) < GIMBAL_RECOVERY_YAW_STALL_VEL)
            {
                g->recovery_yaw_stall_s += dt;
                if (g->recovery_yaw_stall_s >= GIMBAL_RECOVERY_YAW_STALL_S)
                {
                    /* 仍在转动过程中堵住: 换下一个候选角度/方向 (0 <-> ±180) */
                    g->recovery_yaw_candidate =
                        (uint8_t)((g->recovery_yaw_candidate + 1U) % 3U);
                    g->recovery_yaw_target_rel =
                        g->recovery_yaw_candidates[g->recovery_yaw_candidate];
                    g->recovery_yaw_stall_s = 0.0f;
                }
            }
            else
            {
                g->recovery_yaw_stall_s = 0.0f;
            }
        }
    }

    float ytau = gimbal_hold_torque(yrel,
                                    g->yaw_motor->measure.velocity,
                                    g->recovery_yaw_target_rel, 0U,
                                    CFG_GIMBAL_J_YAW, CFG_GIMBAL_B_YAW,
                                    CFG_GIMBAL_FC_YAW);
    float ptau = gimbal_hold_torque(g->pitch_motor->measure.total_position,
                                    g->pitch_motor->measure.velocity,
                                    g->recovery_pitch_target_rad, 0U,
                                    CFG_GIMBAL_J_PITCH, CFG_GIMBAL_B_PITCH,
                                    CFG_GIMBAL_FC_PITCH);
    gimbal_apply_hold_motor_torque(g->yaw_motor, ytau);
    gimbal_apply_hold_motor_torque(g->pitch_motor, ptau);
}

static void gimbal_update_lqr_io(Gimbal_t *g)
{
    if (g == NULL)
        return;
    if (g->imu_data != NULL)
    {
        const float d2r = 0.017453292519943295f;
        g->state.yaw = g->imu_data->YawTotalAngle * d2r;
        g->state.yaw_dot = g->imu_data->Gyro[2];
        g->state.pitch = g->imu_data->Pitch * d2r;
        g->state.pitch_dot = g->imu_data->Gyro[1];
        const float *q = INS_GetQuaternion();
        if (q != NULL)
        {
            for (uint8_t i = 0; i < 4U; i++)
                g->base.q[i] = q[i];
        }
    }
    /* 基座角速度 (0x311): 云台模型阻尼/摩擦作用于关节相对速度.
     * 小陀螺底盘自转时若仍用绝对 IMU 角速度做前馈, 相对速度被漏掉. */
    g->base.pitch_dot = RobotCMD_GetChassisPitchRate();
    g->base.yaw_dot = RobotCMD_GetChassisYawRate();
    float yaw_deg = isfinite(g->cmd_recv.yaw) ? g->cmd_recv.yaw : 0.0f;
    float pitch_deg = isfinite(g->cmd_recv.pitch) ? g->cmd_recv.pitch : 0.0f;
    if (pitch_deg > PITCH_MAX_ANGLE) pitch_deg = PITCH_MAX_ANGLE;
    if (pitch_deg < PITCH_MIN_ANGLE) pitch_deg = PITCH_MIN_ANGLE;
    const float d2r = 0.017453292519943295f;
    float yaw_vel_deg = isfinite(g->cmd_recv.yaw_vel) ? g->cmd_recv.yaw_vel : 0.0f;
    float yaw_acc_deg = isfinite(g->cmd_recv.yaw_acc) ? g->cmd_recv.yaw_acc : 0.0f;
    float pitch_vel_deg = isfinite(g->cmd_recv.pitch_vel) ? g->cmd_recv.pitch_vel : 0.0f;
    float pitch_acc_deg = isfinite(g->cmd_recv.pitch_acc) ? g->cmd_recv.pitch_acc : 0.0f;
    g->ref.yaw.pos = yaw_deg * d2r;
    g->ref.yaw.vel = yaw_vel_deg * d2r;
    g->ref.yaw.acc = yaw_acc_deg * d2r;
    g->ref.pitch.pos = pitch_deg * d2r;
    g->ref.pitch.vel = pitch_vel_deg * d2r;
    g->ref.pitch.acc = pitch_acc_deg * d2r;
    g->ref.source = (fabsf(yaw_vel_deg) > 1.0e-4f ||
                     fabsf(yaw_acc_deg) > 1.0e-4f ||
                     fabsf(pitch_vel_deg) > 1.0e-4f ||
                     fabsf(pitch_acc_deg) > 1.0e-4f)
                        ? REF_SOURCE_AUTO_AIM : REF_SOURCE_REMOTE;
}

/* USB 辨识直接力矩: 两轴切 OPEN_LOOP, 原样发送 N·m.
 * 符号: yaw 正=逆时针(顺时针负); pitch 正=抬头 (电机正方向). */
static void gimbal_apply_debug_torque(DMMotorInstance *motor, float torque_nm)
{
    if (motor == NULL)
        return;
    motor->motor_settings.outer_loop_type = OPEN_LOOP;
    motor->motor_settings.close_loop_type = OPEN_LOOP;
    motor->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor->motor_settings.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL;
    DMMotorSetRef(motor, torque_nm);
    DMMotorEnable(motor);
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    Gimbal_t *g = &gimbal;

    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(g->gimbal_sub, &g->cmd_recv);
    SubGetMessage(g->chassis_feed_sub, (void *)&g->chassis_fetch_data);
    change_spd_ford(g);
    GimbalDebug_Task();
    gimbal_poll_register_dump();
    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    float debug_yaw_nm = 0.0f, debug_pitch_nm = 0.0f;
    if (GimbalDebug_GetTorque(&debug_yaw_nm, &debug_pitch_nm))
    {
        GimbalControl_Reset();
        /* USB 辨识模式优先于 gimbal_cmd: 遥控器离线时也能通过 USB 直接给力矩.
         * 辨识软限位: pitch ∈ [-15°, +30°], yaw 相对本次原点 ±90°, 角速度 ≤ 8 rad/s;
         * 考虑 50 ms 预测越界, 超限立即断力矩并停机. */
        uint8_t limit_hit = 0U;
        if (g->imu_data != NULL)
        {
            float yaw = g->imu_data->YawTotalAngle;
            float pitch = g->imu_data->Pitch;
            float gy = g->imu_data->Gyro[1];
            float gz = g->imu_data->Gyro[2];
            float yaw_origin = yaw;
            if (!GimbalDebug_GetYawOrigin(&yaw_origin))
            {
                GimbalDebug_SetYawOrigin(yaw);
                yaw_origin = yaw;
            }
            float yaw_rel = gimbal_wrap_deg180(yaw - yaw_origin);
            float dt = GIMBAL_DEBUG_LOOKAHEAD_S;
            float yaw_pred = yaw_rel + gz * 57.2957795f * dt;
            float pitch_pred = pitch + gy * 57.2957795f * dt;
            if (fabsf(yaw_rel) > GIMBAL_DEBUG_YAW_LIMIT_DEG ||
                fabsf(yaw_pred) > GIMBAL_DEBUG_YAW_LIMIT_DEG ||
                pitch < GIMBAL_DEBUG_PITCH_MIN_DEG ||
                pitch > GIMBAL_DEBUG_PITCH_MAX_DEG ||
                pitch_pred < GIMBAL_DEBUG_PITCH_MIN_DEG ||
                pitch_pred > GIMBAL_DEBUG_PITCH_MAX_DEG ||
                fabsf(gy) > GIMBAL_DEBUG_SPEED_LIMIT_RADPS ||
                fabsf(gz) > GIMBAL_DEBUG_SPEED_LIMIT_RADPS)
                limit_hit = 1U;
        }
        if (limit_hit)
        {
            GimbalDebug_TripLimit();
            DMMotorStop(g->yaw_motor);
            DMMotorStop(g->pitch_motor);
        }
        else
        {
            gimbal_apply_debug_torque(g->yaw_motor, debug_yaw_nm);
            gimbal_apply_debug_torque(g->pitch_motor, debug_pitch_nm);
        }
        /* USB 直接力矩优先: 不再落入下面的 cmd_recv 模式分支, 否则
         * 遥控离线时的 ZERO_FORCE / LQR 会立刻把电机 Stop/覆盖掉. */
        return;
    }
    if (g->cmd_recv.gimbal_mode != GIMBAL_RECOVERY_MODE)
        g->recovery_hold_valid = 0U;
    g->mode = g->cmd_recv.gimbal_mode;
    if (g->cmd_recv.gimbal_mode == GIMBAL_RECOVERY_MODE)
        gimbal_recovery_hold_step(g);
    else
    switch (g->cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        GimbalControl_Reset();
        DMMotorStop(g->yaw_motor);
        DMMotorStop(g->pitch_motor);
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // LQR + 计算力矩 + 重力/摩擦前馈 (2026-12-19)
        gimbal_update_lqr_io(g);
        if (g->imu_data != NULL &&
            isfinite(g->state.yaw) && isfinite(g->state.pitch) &&
            isfinite(g->state.yaw_dot) && isfinite(g->state.pitch_dot))
        {
            GimbalControl_Update(g);
            gimbal_apply_lqr_torque(g->yaw_motor, g->torque_cmd.yaw, 0U);
            gimbal_apply_lqr_torque(g->pitch_motor, g->torque_cmd.pitch, 1U);
            g->torque_out = g->torque_cmd;
        }
        else
        {
            GimbalControl_Reset();
            g->torque_cmd.yaw = 0.0f;
            g->torque_cmd.pitch = 0.0f;
            g->torque_out = g->torque_cmd;
            DMMotorStop(g->yaw_motor);
            DMMotorStop(g->pitch_motor);
        }
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        GimbalControl_Reset();
        DMMotorEnable(g->yaw_motor);
        DMMotorEnable(g->pitch_motor);
        if (g->yaw_motor != NULL)
        {
            g->yaw_motor->motor_settings.angle_feedback_source = OTHER_FEED;
            g->yaw_motor->motor_settings.speed_feedback_source = OTHER_FEED;
            g->yaw_motor->motor_settings.outer_loop_type = ANGLE_LOOP;
            g->yaw_motor->motor_settings.close_loop_type = ANGLE_LOOP | SPEED_LOOP;
            g->yaw_motor->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
            g->yaw_motor->motor_settings.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL;
        }
        if (g->pitch_motor != NULL)
        {
            g->pitch_motor->motor_settings.outer_loop_type = SPEED_LOOP;
            g->pitch_motor->motor_settings.close_loop_type = SPEED_LOOP;
            g->pitch_motor->motor_settings.speed_feedback_source = MOTOR_FEED;
            g->pitch_motor->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
            g->pitch_motor->motor_settings.feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE;
        }
        DMMotorSetRef(g->yaw_motor, g->cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DMMotorSetRef(g->pitch_motor, g->cmd_recv.pitch_v);
        break;
    case GIMBAL_DEBUG_MODE:
        GimbalControl_Reset();
        DMMotorStop(g->yaw_motor);
        DMMotorStop(g->pitch_motor);
        //g->yaw_motor->stop_flag = MOTOR_DEBUG;
        break;
    case GIMBAL_NAV_MODE:

        break;
    default:
        break;
    }

    // 在合适的地方添加pitch重力补偿前馈力矩
    // 根据IMU姿态/pitch电机角度反馈计算出当前配重下的重力矩
    // ...
    // 设置反馈数据,主要是imu和yaw的ecd
    if (g->imu_data != NULL)
        g->feedback_data.gimbal_imu_data = *g->imu_data;
    g->feedback_data.yaw_motor_single_round_angle = gimbal_yaw_single_round_deg(g);

    // 推送消息
    PubPushMessage(g->gimbal_pub, (void *)&g->feedback_data);
}
