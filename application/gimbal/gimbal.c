#include "gimbal.h"
#include "robot_def.h"
#include "robot_cmd.h"
#include "dmmotor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "gimbal_config.h"
#include <math.h>

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DMMotorInstance *yaw_motor, *pitch_motor;
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等
static float speed_forward;
static float rotate_compensator;


void GimbalInit()
{
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源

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
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2], //&rotate_compensator,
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
            .other_angle_feedback_ptr = &gimba_IMU_data->Pitch,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = (&gimba_IMU_data->Gyro[0]),
            .speed_feedforward_ptr = &speed_forward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .feedforward_flag = SPEED_FEEDFORWARD,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE
        },
    };
    // DM4310 MIT 模式 (力矩由电机模块按串级 PID 计算), 先零力矩使能
    yaw_motor = DMMotorInit(&yaw_config);
    pitch_motor = DMMotorInit(&pitch_config);
    if (yaw_motor != NULL)
    {
        DMMotorSetDMType(yaw_motor, DM4310);
        DMMotorSetTorqueConfig(yaw_motor, &torque_cfg);
        DMMotorSetControlMode(yaw_motor, DM_CTRL_MIT);
        DMMotorSetRef(yaw_motor, 0.0f);
        DMMotorEnable(yaw_motor);
    }
    if (pitch_motor != NULL)
    {
        DMMotorSetDMType(pitch_motor, DM4310);
        DMMotorSetTorqueConfig(pitch_motor, &torque_cfg);
        DMMotorSetControlMode(pitch_motor, DM_CTRL_MIT);
        DMMotorSetRef(pitch_motor, 0.0f);
        DMMotorEnable(pitch_motor);
    }
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}
/* 基座俯仰角速度前馈增益 (档1: 补偿平衡步兵底盘俯仰振荡).
 *
 * 原理: pitch 速度环反馈 Gyro[0] 是云台的"绝对"角速度, 底盘俯仰角速度 ω_b 作为
 * 扰动进入内环. 在速度给定上叠加 +ω_b (即 speed_ref += ω_b) 在代数上等价于把内环
 * 反馈换成"相对角速度" (Gyro[0] - ω_b), 从而把基座角速度从内环误差里消掉, 减小
 * 内环对基座振荡的滞后. 详见 doc/gimbal/云台控制方法及推导.md 第 10 节.
 *
 * 符号需实车核对: 用手前后推车体(云台使能), 若开启前馈后云台世界 Pitch 摆动反而
 * 增大, 说明方向反了, 把本增益取反即可.
 * 近似: 忽略 yaw 云台转角对 pitch 轴的投影 (cos ψ_gimbal ≈ 1) 与底盘 roll. */
#define BASE_PITCH_RATE_FF_GAIN 1.0f

static void change_spd_ford()
{
    if (pitch_motor == NULL)
        return;
    if(pitch_motor->angle_PID.Err > 0)
        speed_forward = pitch_motor->angle_PID.Err > 0.5 ? (5 * cos(gimba_IMU_data->Pitch*PI/360) + 10) : 0;
    else
        speed_forward = pitch_motor->angle_PID.Err < -0.5 ? (5 * cos(gimba_IMU_data->Pitch*PI/360) - 10) : 0;

    /* 基座振荡速度前馈: 仅 GYRO 模式叠加. 该模式 pitch 速度环反馈是绝对角速度
     * Gyro[0], 叠加底盘俯仰角速度正是上面的相对角速度等价变换; FREE 模式速度环
     * 反馈是编码器相对角速度, 无需也不应叠加. */
    if (gimbal_cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE)
        speed_forward += BASE_PITCH_RATE_FF_GAIN * RobotCMD_GetChassisPitchRate();
}

/* DM4310 反馈位置 rad → 单圈角度 0~360 deg (替代原 GM6020 的 ECD 单圈角,
 * 供 robot_cmd 的 CalcOffsetAngle 用). TODO: 需重新标定 YAW_CHASSIS_ALIGN_ECD. */
static float gimbal_yaw_single_round_deg(void)
{
    if (yaw_motor == NULL)
        return 0.0f;
    float deg = yaw_motor->measure.position * 57.295779513f;
    deg = fmodf(deg, 360.0f);
    if (deg < 0.0f)
        deg += 360.0f;
    return deg;
}
/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
    change_spd_ford();
    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        DMMotorStop(yaw_motor);
        DMMotorStop(pitch_motor);
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        DMMotorEnable(yaw_motor);
        DMMotorEnable(pitch_motor);
        if (yaw_motor != NULL)
        {
            yaw_motor->motor_settings.angle_feedback_source = OTHER_FEED;
            yaw_motor->motor_settings.speed_feedback_source = OTHER_FEED;
            yaw_motor->motor_settings.outer_loop_type = ANGLE_LOOP;
        }
        if (pitch_motor != NULL)
        {
            pitch_motor->motor_settings.angle_feedback_source = OTHER_FEED;
            pitch_motor->motor_settings.speed_feedback_source = OTHER_FEED;
            pitch_motor->motor_settings.outer_loop_type = ANGLE_LOOP;
        }
        DMMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        DMMotorEnable(yaw_motor);
        DMMotorEnable(pitch_motor);
        if (yaw_motor != NULL)
        {
            yaw_motor->motor_settings.angle_feedback_source = OTHER_FEED;
            yaw_motor->motor_settings.speed_feedback_source = OTHER_FEED;
        }
        if (pitch_motor != NULL)
        {
            pitch_motor->motor_settings.outer_loop_type = SPEED_LOOP;
            pitch_motor->motor_settings.speed_feedback_source = MOTOR_FEED;
        }
        DMMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DMMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch_v);
        break;
    case GIMBAL_DEBUG_MODE:
        DMMotorStop(yaw_motor);
        //yaw_motor->stop_flag = MOTOR_DEBUG;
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
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = gimbal_yaw_single_round_deg();

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}