// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#ifdef GIMBAL_BOARD
#include "gimbal_debug.h"
#include "buzzer.h"
#endif
#include "general_def.h"
#include "dji_motor.h"
#include "buffer.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h>
#include <string.h>

// 私有宏: yaw 对正时电机反馈角 (YAW_CHASSIS_ALIGN_RAD) 换算为度
#define YAW_ALIGN_ANGLE_DEG (YAW_CHASSIS_ALIGN_RAD * 57.295779513f)
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

/* 遥控器摇杆映射 (SBUS/DBUS 摇杆单边满幅约 ±671) */
#define RC_STICK_MAX                671.0f
#define RC_CHASSIS_VX_MAX_MPS       1.2f    /* rocker_l1 前进/后退最大速度 m/s */
#define RC_CHASSIS_WZ_MAX_RADPS     1.5f    /* rocker_l_ 左/右转最大角速度 rad/s */
#define RC_GIMBAL_YAW_RATE_MAX_DPS  120.0f  /* rocker_r_ yaw 最大角速度 deg/s */
#define RC_GIMBAL_PITCH_RATE_MAX_DPS 60.0f  /* rocker_r1 pitch 最大角速度 deg/s */
#define RC_GIMBAL_YAW_LEAD_LIMIT_DEG 90.0f  /* 目标相对当前 yaw 最大超前角 */
#ifdef GIMBAL_BOARD
#define RC_CMD_DT_S                 0.002f  /* RobotCMDTask 500 Hz (gimbal) */
#else
#define RC_CMD_DT_S                 0.005f  /* RobotCMDTask 200 Hz */
#endif

/* SBUS 开关阈值 (通道值约 -671/0/353/671) 与工作模式编码 */
#define RC_SBUS_HIGH_671            500
#define RC_SBUS_LOW_NEG671         (-500)
#define RC_SBUS_MID_ABS             200
#define RC_SBUS_UP353_MIN           200
#define RC_SBUS_UP353_MAX           500
#define RC_SBUS_LEG_MIN_MM          120U /* LS 最小腿长: 高于 115mm 卡死线 */
#define RC_SBUS_LEG_MAX_MM          300U /* 仿真 310mm+ 站立失稳, 300mm 稳定 */
#define RC_SBUS_LEG_ZONE_HYST       12   /* LS 分区边界回差, 防开关噪声抖动 */
#ifdef GIMBAL_BOARD
#define RC_SBUS_PULSE_TICKS         50U  /* 500 Hz 下 100 ms 请求脉冲 */
#else
#define RC_SBUS_PULSE_TICKS         20U  /* 200 Hz 下 100 ms 请求脉冲 */
#endif

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm1; // 0x312 运动包
static CANCommInstance *cmd_can_comm2; // 0x313 航向/模式包
static CANCommInstance *cmd_can_comm3; // 0x314 辅助包
#endif

/* 底盘板 -> 云台板反馈 (0x311/0x315/0x316), Ozone 可直接查看 */
Chassis_Fb_State_s g_chassis_fb_state;
Chassis_Fb_Leg_s g_chassis_fb_leg;
Chassis_Fb_Status_s g_chassis_fb_status;
/* 最近一次收到底盘反馈 (0x311/0x315/0x316) 的时刻; 超时清零三路反馈 */
static uint32_t chassis_fb_last_ms = 0U;
#define CHASSIS_FB_TIMEOUT_MS 200U

/* 底盘俯仰角速度 (rad/s, 抬头为正), 供云台 pitch 速度前馈补偿基座振荡 */
float RobotCMD_GetChassisPitchRate(void)
{
    return (float)g_chassis_fb_state.pitch_rate_mrads * 0.001f;
}

float RobotCMD_GetChassisYawRate(void)
{
    return (float)g_chassis_fb_state.wz_mrads * 0.001f;
}

/* 工作模式请求 (0 Depart / 1 Follow / 2 Gyro), 由操作手通道自行置位 */
volatile ChassisWorkMode_e chassis_work_mode_req = CHASSIS_WORK_DEPART;
/* 手动跳跃请求/使能 (13.8), 上升沿由底盘状态机消费 */
volatile uint8_t chassis_jump_request = 0U;
volatile uint8_t chassis_jump_enable = 0U;
/* 遥控 SD 边沿触发: 翻倒自救 / 上台阶 (云台板 -> 底盘 0x312 flags) */
volatile uint8_t chassis_recovery_request = 0U;
volatile uint8_t chassis_step_request = 0U;
static uint16_t sbus_leg_target_mm = 0U; /* 遥控 LS 手动腿长目标 mm, 0=无 */
#ifdef SBUS
static uint16_t sbus_recovery_pulse = 0U;
static uint16_t sbus_step_pulse = 0U;
static uint8_t sbus_sd_initialized = 0U;
static int8_t sbus_sd_last = 0;
static int8_t sbus_leg_zone = 0;
#endif

/* 发送前的暂存 (不是 CAN 包; 打包时再拆成 8 字节协议包) */
typedef struct { float vx, vy; } CmdStagingMotion;
typedef struct { float wz; float offset_angle_deg; } CmdStagingHeading;
typedef struct
{
    uint8_t chassis_mode, supercap_enable, ui_init_enable;
    uint8_t friction_mode, peek_mode, leg_switch, reverse_flag;
} CmdStagingMode;

static CmdStagingMotion chassis_cmd_1send;
static CmdStagingHeading chassis_cmd_2send;
static CmdStagingMode chassis_cmd_3send;
static Chassis_Ctrl_Cmd_s chassis_cmd_send;
static Chassis_Ctrl_Motion_s chassis_tx_motion;
static Chassis_Ctrl_Heading_s chassis_tx_heading;
static Chassis_Ctrl_Aux_s chassis_tx_aux;
static uint8_t chassis_tx_seq;


static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回

/* 视觉目标有效性: 用独立 vision_valid 判断, 不把 yaw==0/pitch==0 当无目标
 * (0° 是合法目标); 超时由 master_process 保留最后角度并清 vision_valid. */
static uint8_t VisionTargetValid(void)
{
    return (vision_recv_data != 0 &&
            vision_recv_data->vision_valid != 0U &&
            vision_recv_data->aim_mode != 0U &&
            vision_recv_data->yaw < 180.0f &&
            vision_recv_data->yaw > -180.0f &&
            vision_recv_data->pitch < PITCH_MAX_ANGLE &&
            vision_recv_data->pitch > PITCH_MIN_ANGLE) ? 1U : 0U;
}

static uint8_t VisionFireValid(void)
{
    return (vision_recv_data != 0 &&
            vision_recv_data->vision_valid != 0U &&
            vision_recv_data->fire_valid != 0U &&
            vision_recv_data->fire_tem == 1U) ? 1U : 0U;
}

static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static float YawTargetNearCurrent(float target_deg);

static void VisionApplyGimbalTarget(void)
{
    if (!VisionTargetValid())
        return;
    gimbal_cmd_send.yaw = YawTargetNearCurrent(vision_recv_data->yaw);
    gimbal_cmd_send.pitch = vision_recv_data->pitch;
    gimbal_cmd_send.yaw_vel = vision_recv_data->yaw_vel;
    gimbal_cmd_send.yaw_acc = vision_recv_data->yaw_acc;
    gimbal_cmd_send.pitch_vel = vision_recv_data->pitch_vel;
    gimbal_cmd_send.pitch_acc = vision_recv_data->pitch_acc;
}
static Vision_Send_s vision_send_data;  // 视觉发送数据
static Nav_Recv_s *nav_recv_data;

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息
static buf_t *buffer_yaw, *buffer_pitch, *buffer_delay_yaw; 
static Robot_Status_e robot_state; // 机器人整体工作状态
static uint8_t flag=1;
static float aligned_total_yaw, aligned_total_pitch, delayed_total_yaw;
static float rnm;
static uint8_t reverse_flag=0;

static float rc_norm_stick(int16_t value)
{
    float x = (float)value / RC_STICK_MAX;
    if (x > 1.0f) x = 1.0f;
    if (x < -1.0f) x = -1.0f;
    return x;
}

/* 左摇杆: rocker_l_ = 底盘转弯 (-671 左转最大, +671 右转最大);
 *         rocker_l1 = 前进/后退 (+671 前进最大, -671 后退最大).
 * 底盘线上 vx_mmps 采用云台板符号, 底盘接收后取反, 所以前进给负值;
 * wz 逆时针(左转)为正, 故右转正摇杆映射负 wz. */
static void RcApplyChassisStick(void)
{
    float turn = rc_norm_stick(rc_data[TEMP].rc.rocker_l_);
    float fwd  = rc_norm_stick(rc_data[TEMP].rc.rocker_l1);
    /* BuildMotionPacket: vx_mmps = chassis_cmd_send.vx / 6 */
    chassis_cmd_send.vx = -6000.0f * fwd * RC_CHASSIS_VX_MAX_MPS;
    chassis_cmd_send.vy = 0.0f;
    chassis_cmd_send.wz = -turn * RC_CHASSIS_WZ_MAX_RADPS;
}

/* 右摇杆: rocker_r_ = yaw 转动速度 (-671 左转最大, +671 右转最大);
 *         rocker_r1 = pitch 抬头/低头速度 (+671 抬头最大, -671 低头最大).
 * IMU yaw 顺时针为负; IMU pitch 低头为正, 因此右转/抬头都映射为负增量. */
static void RcApplyGimbalStickRates(float dt)
{
    float yaw_stick   = rc_norm_stick(rc_data[TEMP].rc.rocker_r_);
    float pitch_stick = rc_norm_stick(rc_data[TEMP].rc.rocker_r1);
    float yaw_rate_dps   = -yaw_stick * RC_GIMBAL_YAW_RATE_MAX_DPS;
    float pitch_rate_dps = -pitch_stick * RC_GIMBAL_PITCH_RATE_MAX_DPS;

    float new_yaw = gimbal_cmd_send.yaw + yaw_rate_dps * dt;
    float lead = new_yaw - delayed_total_yaw;
    if (lead > RC_GIMBAL_YAW_LEAD_LIMIT_DEG)
        new_yaw = delayed_total_yaw + RC_GIMBAL_YAW_LEAD_LIMIT_DEG;
    else if (lead < -RC_GIMBAL_YAW_LEAD_LIMIT_DEG)
        new_yaw = delayed_total_yaw - RC_GIMBAL_YAW_LEAD_LIMIT_DEG;
    gimbal_cmd_send.yaw = new_yaw;

    gimbal_cmd_send.pitch += pitch_rate_dps * dt;
}

/* 上板统一的 ZERO_FORCE 硬停命令: 云台/底盘/发射零输出, 清一次性请求。
 * sync_gimbal_pose=1 时把云台目标同步到当前姿态, 防止重新使能瞬间跳变。 */
static void CmdApplyZeroForce(uint8_t sync_gimbal_pose)
{
    gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    if (sync_gimbal_pose)
    {
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Pitch;
    }
    chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0.0f;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    chassis_recovery_request = 0U;
    chassis_step_request = 0U;
#ifdef SBUS
    sbus_leg_target_mm = 0U;
    sbus_recovery_pulse = 0U;
    sbus_step_pulse = 0U;
#endif
}

void syncWithVisionSystem()
{
    // aligned_total_yaw = BUFUpdata(buffer_yaw, gimbal_fetch_data.gimbal_imu_data.YawTotalAngle, 1);
    // aligned_total_pitch = BUFUpdata(buffer_pitch, gimbal_fetch_data.gimbal_imu_data.Roll, 1);
}

void RobotCMDInit()
{
#ifdef USART_VT13
    USART_H7_SetBaudRateOnly(RC_USART_HANDLE, RC_USART_BAUD);
#endif
    /* 串口由 remote_control.h 的 RC_USART_HANDLE 宏选择 (DBUS->huart5 / VT13->huart1);
     * DBUS 的 UART5 已在 CubeMX 配为 100000 9E1 RX, 无需重新设波特率. */
    rc_data = RemoteControlInit(RC_USART_HANDLE);
    // nav_recv_data = NavInit(&huart9);
    vision_recv_data = VisionInit(&huart10, syncWithVisionSystem); // 视觉通信串口

    buffer_yaw = BUFRegister();
    buffer_pitch = BUFRegister();
    buffer_delay_yaw = BUFRegister();
    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));


#ifdef GIMBAL_BOARD
    // 初始化三个独立的CAN通信实例，每个实例负责发送一个结构体
    
    /* 0x312 MOTION */
    CANComm_Init_Config_s comm_conf1 = {
        .can_config = { .can_handle = &hcan1,
                        .tx_id = CHASSIS_CAN_ID_G2C_MOTION,
                        .rx_id = CHASSIS_CAN_ID_C2G_STATE },
        .target_struct_len = sizeof(Chassis_Ctrl_Motion_s),
    };
    cmd_can_comm1 = CANCommInit(&comm_conf1);

    /* 0x313 HEADING/MODE */
    CANComm_Init_Config_s comm_conf2 = {
        .can_config = { .can_handle = &hcan1,
                        .tx_id = CHASSIS_CAN_ID_G2C_HEADING,
                        .rx_id = CHASSIS_CAN_ID_C2G_LEG },
        .target_struct_len = sizeof(Chassis_Ctrl_Heading_s),
    };
    cmd_can_comm2 = CANCommInit(&comm_conf2);

    /* 0x314 AUX */
    CANComm_Init_Config_s comm_conf3 = {
        .can_config = { .can_handle = &hcan1,
                        .tx_id = CHASSIS_CAN_ID_G2C_AUX,
                        .rx_id = CHASSIS_CAN_ID_C2G_STATUS },
        .target_struct_len = sizeof(Chassis_Ctrl_Aux_s),
    };
    cmd_can_comm3 = CANCommInit(&comm_conf3);
#endif // GIMBAL_BOARD
    
    gimbal_cmd_send.pitch = 0;

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
    shoot_cmd_send.shoot_mode = SHOOT_ON;
    shoot_cmd_send.shoot_rate = 4;
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
/* 把角度折到 [-180, 180) 度, 处理 yaw 过 0/±180 时的跳变. */
static float WrapDeg180(float angle)
{
    angle = fmodf(angle, 360.0f);
    if (angle > 180.0f)
        angle -= 360.0f;
    else if (angle <= -180.0f)
        angle += 360.0f;
    return angle;
}

/* 将单圈目标角转换成离当前多圈 YawTotalAngle 最近的连续目标,
 * 避免目标从 +179° 跳到 -179° 时云台反向绕一圈. */
static float YawTargetNearCurrent(float target_deg)
{
    float cur = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    return cur + WrapDeg180(target_deg - cur);
}

static void CalcOffsetAngle()
{
    float angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 当前 yaw 电机单圈角 0~360
    /* yaw 电机顺时针为负, 对正时反馈角为 YAW_CHASSIS_ALIGN_RAD.
     * 单圈角过 0 时由 WrapDeg180 保证相对角连续. */
    chassis_cmd_send.offset_angle = WrapDeg180(angle - YAW_ALIGN_ANGLE_DEG);
}

/* 倒地恢复 YawFront: 底盘 0x316 STATUS.flags YAW_ALIGN_REQ 请求把云台 yaw 按
 * 就近原则转到朝前(0°)或朝后(±180°); 到位后 0x313 HEADING.flags YAW_ALIGNED
 * 回报. 相对角取 chassis_cmd_send.offset_angle (deg, [-180,180]). */
#define YAW_ALIGN_TOL_DEG   5.0f
#define YAW_ALIGN_KP        0.3f
#define YAW_ALIGN_ERR_SIGN  1.0f /* TODO: 实车若转向相反改 -1.0f */
static uint8_t yaw_align_done = 0U;

static void RecoveryYawFront(void)
{
    uint8_t req = (g_chassis_fb_status.flags & CHASSIS_STATUS_YAW_ALIGN_REQ) ? 1U : 0U;
    if (!req || gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        yaw_align_done = 0U;
        return;
    }
    {
        float rel = chassis_cmd_send.offset_angle; /* deg */
        float target = (fabsf(rel) <= 90.0f) ? 0.0f : ((rel > 0.0f) ? 180.0f : -180.0f);
        float err = target - rel;
        if (err > 180.0f) err -= 360.0f;
        if (err < -180.0f) err += 360.0f;
        if (fabsf(err) <= YAW_ALIGN_TOL_DEG)
            yaw_align_done = 1U;
        else
            yaw_align_done = 0U;
        if (gimbal_cmd_send.gimbal_mode == GIMBAL_RECOVERY_MODE)
        {
            /* Recovery 保持模式由 GimbalTask 用电机编码器锁 0/±180, 这里只把
             * 退出后的 GYRO 目标同步到当前 IMU 姿态, 避免恢复完成瞬间跳变。 */
            gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
            gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Pitch;
        }
        else if (yaw_align_done)
        {
            gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        }
        else
        {
            gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle
                                  + YAW_ALIGN_ERR_SIGN * YAW_ALIGN_KP * err;
        }
    }
}

/**
 * @brief 将完整的控制命令拆分为三个独立的结构体
 */
static void SplitChassisCommands()
{
    // 将完整的chassis_cmd_send拆分为三个独立的结构体
    chassis_cmd_1send.vx = chassis_cmd_send.vx;
    chassis_cmd_1send.vy = chassis_cmd_send.vy;
    
    chassis_cmd_2send.wz = chassis_cmd_send.wz;
    chassis_cmd_2send.offset_angle_deg = chassis_cmd_send.offset_angle;
    
    chassis_cmd_3send.chassis_mode = (uint8_t)chassis_cmd_send.chassis_mode;
    chassis_cmd_3send.friction_mode = (uint8_t)shoot_cmd_send.friction_mode;
}

#ifdef SBUS
/* SBUS 通道值: 353(上) / 671(下) 为两档开关; -671/0/671 为三档开关。 */
static uint8_t RcSbusIsHigh671(int16_t v)
{
    return (v > RC_SBUS_HIGH_671) ? 1U : 0U;
}

/* 两档开关低端(上)判定。用户标注的 "353" 是接收机原始通道值, 本解析减去
 * RC_CH_VALUE_OFFSET(1024) 后为 -671; 同时兼容 +353 的旧描述值。 */
static uint8_t RcSbusIsUp353(int16_t v)
{
    if (v < -RC_SBUS_MID_ABS) return 1U;
    if (v > RC_SBUS_UP353_MIN && v < RC_SBUS_UP353_MAX) return 1U;
    return 0U;
}

/* LS 腿长目标: 353(上)=最大腿长, 671(下)=最小腿长。
 * 按区间映射到固定档位, 不做连续线性插值, 避免开关/通道噪声
 * 让腿长目标连续抖动; 边界带回差。共 5 档: 300/255/210/165/120 mm。 */
static uint16_t RcSbusLegTargetMm(int16_t ls)
{
    static const int16_t bounds[4] = {415, 480, 545, 610};
    static const uint16_t lengths[5] = {300U, 255U, 210U, 165U, 120U};
    int z = sbus_leg_zone;
    while (z < 4 && ls >= (int16_t)(bounds[z] + RC_SBUS_LEG_ZONE_HYST))
        z++;
    while (z > 0 && ls < (int16_t)(bounds[z - 1] - RC_SBUS_LEG_ZONE_HYST))
        z--;
    sbus_leg_zone = (int8_t)z;
    return lengths[z];
}

/* RS 全车使能: 低端(用户称353)=正常, 671=失能; 其余异常值按失能处理 */
static uint8_t RcSbusRsNormal(int16_t rs)
{
    return RcSbusIsUp353(rs);
}

/* SD 三态: 0=中位, 1=671(下, 上台阶), 2=低端(上, 用户称353, 翻倒自救) */
static int8_t RcSbusSdState(int16_t sd)
{
    if (sd > RC_SBUS_HIGH_671)
        return 1;
    if (sd < -RC_SBUS_MID_ABS)
        return 2;
    if (sd > RC_SBUS_UP353_MIN && sd < RC_SBUS_UP353_MAX)
        return 2;
    if (sd >= -RC_SBUS_MID_ABS && sd <= RC_SBUS_MID_ABS)
        return 0;
    return 0;
}

static void RcSbusResetState(void)
{
    sbus_recovery_pulse = 0U;
    sbus_step_pulse = 0U;
    sbus_sd_initialized = 0U;
    sbus_sd_last = 0;
    sbus_leg_zone = 0;
    sbus_leg_target_mm = 0U;
    chassis_recovery_request = 0U;
    chassis_step_request = 0U;
}

/* SBUS 开关与摇杆控制:
 *   SF a[7]  353=摩擦轮关 / 671=摩擦轮开
 *   SH a[9]  353=拨盘停   / 671=三连发
 *   LS a[11] 353=最大腿长 / 671=最小腿长 (注意: 通道大值对应最小腿长)
 *   RS a[12] 671=全车失能 / 353=正常工作 (由 EmergencyHandler 执行)
 *   SA a[4]  -671=小陀螺 / 0=不跟随 / 671=跟随
 *   SB a[5]  -671=自瞄   / 0=未定义 / 671=手动瞄准
 *   SD a[8]  0->353=执行一次 recovery; 0->671=执行一次上台阶 */
static void RcSbusControl(void)
{
    const RC_ctrl_t *rc = &rc_data[TEMP];
    const int16_t sa = rc->rc.a[4];
    const int16_t sb = rc->rc.a[5];
    const int16_t sd = rc->rc.a[8];
    const int16_t sf = rc->rc.a[7];
    const int16_t sh = rc->rc.a[9];
    const int16_t ls = rc->rc.a[11];
    const int16_t rs = rc->rc.a[12];
    const uint8_t rs_normal = RcSbusRsNormal(rs);
    const int8_t sd_now = RcSbusSdState(sd);

    /* 边沿检测始终更新: 失能期间拨动 SD 不应在恢复使能后补触发 */
    if (!sbus_sd_initialized)
    {
        sbus_sd_initialized = 1U;
        sbus_sd_last = sd_now;
    }

    if (!rs_normal)
    {
        /* 全车失能: 统一走 ZERO_FORCE 停止命令 */
        CmdApplyZeroForce(1U);
        sbus_sd_last = sd_now;
        return;
    }

    /* 一次性请求脉冲计数 (100 ms), 由 BuildMotionPacket 发往底盘 */
    if (sbus_recovery_pulse > 0U)
        sbus_recovery_pulse--;
    if (sbus_step_pulse > 0U)
        sbus_step_pulse--;
    if (sbus_sd_initialized && sbus_sd_last == 0)
    {
        if (sd_now == 2) /* 0 -> 353: 翻倒自救 recovery */
        {
            if (robot_state == ROBOT_READY)
                sbus_recovery_pulse = RC_SBUS_PULSE_TICKS;
            sbus_step_pulse = 0U;
        }
        else if (sd_now == 1) /* 0 -> 671: 上台阶 step */
        {
            if (robot_state == ROBOT_READY)
                sbus_step_pulse = RC_SBUS_PULSE_TICKS;
            sbus_recovery_pulse = 0U;
        }
    }
    sbus_sd_last = sd_now;
    chassis_recovery_request = (sbus_recovery_pulse > 0U) ? 1U : 0U;
    chassis_step_request = (sbus_step_pulse > 0U) ? 1U : 0U;

    /* SA: 底盘/云台跟随模式 */
    if (sa < RC_SBUS_LOW_NEG671)
    {
        chassis_work_mode_req = CHASSIS_WORK_GYRO;
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
    }
    else if (sa > RC_SBUS_HIGH_671)
    {
        chassis_work_mode_req = CHASSIS_WORK_FOLLOW;
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    }
    else
    {
        chassis_work_mode_req = CHASSIS_WORK_DEPART;
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    }

    /* SB: -671 自瞄 (有有效视觉目标时跟踪), 其余按手动摇杆瞄准 */
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    {
        uint8_t auto_aim = (sb < RC_SBUS_LOW_NEG671) ? 1U : 0U;
        /* 必须要求视觉数据非零且合法: 无视觉时 yaw=pitch=0 也会通过范围
         * 判断, 导致自瞄档(当前 SB=-671)永远锁死在 0°, 摇杆完全无反应。 */
        uint8_t vision_ok = VisionTargetValid();
        if (auto_aim && vision_ok)
        {
            VisionApplyGimbalTarget();
            rnm = -vision_recv_data->pitch;
        }
        else
        {
            RcApplyGimbalStickRates(RC_CMD_DT_S);
        }
    }

    /* 左摇杆底盘速度 */
    RcApplyChassisStick();

    /* SF/SH 发射 */
    if (RcSbusIsHigh671(sf))
        shoot_cmd_send.friction_mode = FRICTION_ON;
    else
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    if (RcSbusIsHigh671(sh) && shoot_cmd_send.friction_mode == FRICTION_ON)
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;

    /* LS: 353(上)=最大腿长, 671(下)=最小腿长, 分区固定档位映射 */
    sbus_leg_target_mm = RcSbusLegTargetMm(ls);
}
#endif /* SBUS */

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static uint8_t gimbal_flag=0,vision_flag=0;
static void RemoteControlSet()
{
    // 控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
#ifdef SBUS
    RcSbusControl();
#endif
#ifdef DBUS
    if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 左侧开关状态[下],底盘和云台分离,底盘保持不转动
    {
        nav_recv_data->vx = 0;
        nav_recv_data->vy = 0;
        nav_recv_data->wz = 0;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }else
    if (switch_is_mid(rc_data[TEMP].rc.switch_left)  && VisionTargetValid()) // 左侧开关状态[中],导航模式 && (vision_recv_data->yaw || vision_recv_data->pitch)
    {
        //  待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
        // ...
        if(vision_recv_data->yaw < 180 &&
           vision_recv_data->pitch < PITCH_MAX_ANGLE && 
           vision_recv_data->yaw > -180 && 
           vision_recv_data->pitch > PITCH_MIN_ANGLE) // 异常数据判断
        {
             // chassis_cmd_send.yaw = aligned_total_yaw + vision_recv_data->yaw;gimbal_fetch_data.gimbal_imu_data.YawTotalAngle
            VisionApplyGimbalTarget();
             rnm = -vision_recv_data->pitch;
        }

        // chassis_cmd_send.vy = nav_recv_data->vx * 19500; // _水平方向
        // chassis_cmd_send.vx = nav_recv_data->vy * 19500; // 1数值方向
        // chassis_cmd_send.wz = nav_recv_data->wz;
        // gimbal_cmd_send.pitch = 0;
    }
    // else
    // {
    //     chassis_cmd_send.vx = +26.0f * (float)rc_data[TEMP].rc.rocker_l_; // _水平方向
    //     chassis_cmd_send.vy = +26.0f * (float)rc_data[TEMP].rc.rocker_l1; // 1数值方向
    // }

    // 云台参数,确定云台控制数据

    // 左侧开关状态为[下],或视觉未识别到目标,纯遥控器拨杆控制
    if (switch_is_down(rc_data[TEMP].rc.switch_left) || !VisionTargetValid())
    { // 右摇杆 -> yaw/pitch 转动速度 (200 Hz 积分到目标角)
        RcApplyGimbalStickRates(RC_CMD_DT_S);
    }
#endif
#ifdef USART_VT13
    if (rc_data[TEMP].rc.switch_m==2&&rc_data[TEMP].rc.button_l==1) // 左侧开关状态[下],底盘和云台分离,底盘保持不转动
    {
        nav_recv_data->vx = 0;
        nav_recv_data->vy = 0;
        nav_recv_data->wz = 0;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        vision_flag=0;
    }
    else if(rc_data[TEMP].rc.switch_m==1&&rc_data[TEMP].rc.button_l==1)
    {
        vision_flag=1;
        gimbal_flag=1;
    }
    if (vision_flag == 1  && VisionTargetValid()) // 左侧开关状态[中],导航模式 && (vision_recv_data->yaw || vision_recv_data->pitch)
    {
        //  待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
        // ...
        if(vision_recv_data->yaw < 180 &&
           vision_recv_data->pitch < PITCH_MAX_ANGLE && 
           vision_recv_data->yaw > -180 && 
           vision_recv_data->pitch > PITCH_MIN_ANGLE) // 异常数据判断
        {
             // chassis_cmd_send.yaw = aligned_total_yaw + vision_recv_data->yaw;gimbal_fetch_data.gimbal_imu_data.YawTotalAngle
             VisionApplyGimbalTarget();
             rnm = -vision_recv_data->pitch;
        }
    }
    if (rc_data[TEMP].rc.switch_m==2&&rc_data[TEMP].rc.button_l==1)
    { // 按照摇杆的输出大小进行角度增量,增益系数需调整
        gimbal_flag=0;
    }
    if (gimbal_flag==0 || !VisionTargetValid())
    { // 右摇杆 -> yaw/pitch 转动速度
        RcApplyGimbalStickRates(RC_CMD_DT_S);
    }
#endif // DEBUG
    // 云台软件限位
    gimbal_cmd_send.pitch = gimbal_cmd_send.pitch > PITCH_MIN_ANGLE ? gimbal_cmd_send.pitch : PITCH_MIN_ANGLE;
    gimbal_cmd_send.pitch = gimbal_cmd_send.pitch < PITCH_MAX_ANGLE ? gimbal_cmd_send.pitch : PITCH_MAX_ANGLE;
    #ifdef DBUS
    
    // 左摇杆: rocker_l_ 转弯, rocker_l1 前进/后退
    RcApplyChassisStick();
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) 
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;   
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    }
    else if (switch_is_down(rc_data[TEMP].rc.switch_right))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW; 
        // gimbal_cmd_send.gimbal_mode = GIMBAL_DEBUG_MODE;
        // gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        // gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Pitch;
        // gimbal_cmd_send.gimbal_mode =  GIMBAL_DEBUG_MODE;
    }
    // 发射参数
    // 摩擦轮控制,拨轮向上打为负,向下为正
    if(rc_data[TEMP].rc.dial < -100 && rc_data[TEMP].rc.dial > -175)
    {
        //gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Pitch;
    }
    if (rc_data[TEMP].rc.dial < -200||switch_is_mid(rc_data[TEMP].rc.switch_left)) // 向上超过100,打开摩擦轮
        shoot_cmd_send.friction_mode = FRICTION_ON;
    else
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
    if ((rc_data[TEMP].rc.dial < -500||VisionFireValid())&&shoot_cmd_send.friction_mode==FRICTION_ON)
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,LOAD_BURSTFIRE
    #endif // DEBUG
    #ifdef USART_VT13
    
    // 左摇杆: rocker_l_ 转弯, rocker_l1 前进/后退
    RcApplyChassisStick();
    if (rc_data[TEMP].rc.switch_m==0&&rc_data[TEMP].rc.button_r==1) 
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;   
    }
    else if (rc_data[TEMP].rc.switch_m==1&&rc_data[TEMP].rc.button_r==1)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    }
    else if (rc_data[TEMP].rc.switch_m==2&&rc_data[TEMP].rc.button_r==1)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW; 
        // gimbal_cmd_send.gimbal_mode = GIMBAL_DEBUG_MODE;
        // gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        // gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Pitch;
        // gimbal_cmd_send.gimbal_mode =  GIMBAL_DEBUG_MODE;
    }
    // 发射参数
    // 摩擦轮控制,拨轮向上打为负,向下为正
    if (rc_data[TEMP].rc.trigger_cutton==1) // 向上超过100,打开摩擦轮
        shoot_cmd_send.friction_mode = FRICTION_ON;
    else
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
    if ((rc_data[TEMP].rc.dial < -100||VisionFireValid())&&shoot_cmd_send.friction_mode==FRICTION_ON)
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,LOAD_BURSTFIRE
    #endif // DEBUG
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static float hang_height=0.0;
uint8_t ui_flag=0;
static void MouseKeySet()
{
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    chassis_cmd_send.vx = -rc_data[TEMP].key[KEY_PRESS].s * 12000 + rc_data[TEMP].key[KEY_PRESS].w * 12000; // 系数待测
    chassis_cmd_send.vy = -rc_data[TEMP].key[KEY_PRESS].d * 12000 + rc_data[TEMP].key[KEY_PRESS].a * 12000;
    if(gimbal_cmd_send.yaw - delayed_total_yaw < 60 && gimbal_cmd_send.yaw - delayed_total_yaw > -60)
    {
        gimbal_cmd_send.yaw -= (float)rc_data[TEMP].mouse.x / 660 * 10; // 顺时针/向右为负
    }
    else if(gimbal_cmd_send.yaw - delayed_total_yaw > 60)
    {
        gimbal_cmd_send.yaw = delayed_total_yaw + 60;
    }
    else
    {
        gimbal_cmd_send.yaw = delayed_total_yaw - 60;
    }
    hang_height += (float)rc_data[TEMP].mouse.z / 660 /10.0;//系数待测
    if(hang_height<0)hang_height=0;
    gimbal_cmd_send.pitch -= (float)rc_data[TEMP].mouse.y / 660 * 5;
    shoot_cmd_send.fair_flag = rc_data[TEMP].mouse.press_l;
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键开超电
    {
        case 0:
            chassis_cmd_3send.supercap_enable = 0;
            break;
        default:
            chassis_cmd_3send.supercap_enable = 1;
            break; 
    }   
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Q]%2)
    {
    case 1:
        shoot_cmd_send.load_mode = LOAD_REVERSE; 
        reverse_flag = 1 ;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_STOP;
        reverse_flag = 0 ;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_B] % 2) // 关节电机供电
    {
        case 0:
            chassis_cmd_3send.leg_switch=0;
            break;
        default:
            chassis_cmd_3send.leg_switch=1;
            break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_G]%2) // ui初始化
    {
        case 1:
            /*
            for(int i = 0; i < 5; i++)
                MyUIInit();
            */
            chassis_cmd_3send.ui_init_enable=1;
            rc_data[TEMP].key_count[KEY_PRESS][Key_G] = 0;
            break;
        default:
            ui_flag=0;
            chassis_cmd_3send.ui_init_enable=0;
            break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // 底盘模式
    {
        case 0:
            chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
            break;
        case 1:
            chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
            break;
        case 2:
            chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
            break;
        default:
            break;
    }
    if ((rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 2) == 0)
        chassis_cmd_3send.peek_mode = peek_none;
    switch (rc_data[TEMP].mouse.press_r) // 右键设置自瞄
    {
        case 1:
            if (VisionTargetValid()) // 视觉目标新鲜且合法
            {
                // chassis_cmd_send.yaw = aligned_total_yaw + vision_recv_data->yaw;gimbal_fetch_data.gimbal_imu_data.YawTotalAngle
                VisionApplyGimbalTarget();
                rnm = -vision_recv_data->pitch;
            }
            if(reverse_flag==0)
            {
                if (VisionFireValid()&&shoot_cmd_send.friction_mode==FRICTION_ON)
                    shoot_cmd_send.load_mode = LOAD_3_BULLET;
                else
                    shoot_cmd_send.load_mode = LOAD_STOP;
            }
            break;
        default:
            if(reverse_flag==0)
            {
                switch (rc_data [TEMP].mouse.press_l) // 左键设置发射模式
                {
                    case 0:
                        shoot_cmd_send.load_mode = LOAD_STOP;
                        break;
                    case 1:
                        if(shoot_cmd_send.friction_mode==FRICTION_ON)
                            shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
                        break;
                }
            }
            break;
    }
    if (rc_data[TEMP].key->q/* condition */)
    {
        gimbal_cmd_send.pitch = -gimbal_fetch_data.gimbal_imu_data.Roll;
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        /* code */
    }
    gimbal_cmd_send.pitch = gimbal_cmd_send.pitch > PITCH_MIN_ANGLE ? gimbal_cmd_send.pitch : PITCH_MIN_ANGLE;
    gimbal_cmd_send.pitch = gimbal_cmd_send.pitch < PITCH_MAX_ANGLE ? gimbal_cmd_send.pitch : PITCH_MAX_ANGLE;
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static uint8_t last_button_state = 0;    // 记录上一次按钮状态
static uint8_t press_count = 0;          // 按下次数计数器
static void EmergencyHandler()
{
#ifdef SBUS
    /* RS a[12]: 353 正常工作, 671 全车失能 (异常值/遥控离线均按失能处理) */
    if (!RemoteControlIsOnline() || !RcSbusRsNormal(rc_data[TEMP].rc.a[12]))
    {
        uint8_t remote_online = RemoteControlIsOnline();
        robot_state = ROBOT_STOP;
        CmdApplyZeroForce(1U);
#ifdef GIMBAL_BOARD
        /* 遥控在线且 RS 主动失能时撤销 USB GT; 遥控离线时允许 USB 调试
         * 直接力矩/目标绕过离线失能 (辨识用), 由 GT 超时/GS/E,1 兜底. */
        if (remote_online)
            GimbalDebug_Stop();
#endif
    }
    else
    {
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
    }
#elif defined(DBUS)
    // 拨轮的向下拨超过一半进入急停模式.注意向打时下拨轮是正
    if (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP) // 还需添加重要应用和模块离线的判断
    {
        robot_state = ROBOT_STOP;
        CmdApplyZeroForce(1U);
        // LOGERROR("[CMD] emergency stop!");
    }
    if (rc_data[TEMP].rc.dial < -300 || robot_state == ROBOT_READY)
    {
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        // LOGINFO("[CMD] reinstate, robot ready");
    }
#endif
#ifdef USART_VT13
    uint8_t cur_button_state = rc_data[TEMP].rc.button_stop;
    // 检测上升沿（按下瞬间）
    if (cur_button_state == 1 && last_button_state == 0)
    {
        press_count++;
        if (press_count >= 1)
        {
            press_count = 0;   // 计数满5，清零计数器

            // 翻转机器人状态
            if (robot_state == ROBOT_READY)
            {
                // 就绪 -> 停止
                robot_state = ROBOT_STOP;
                CmdApplyZeroForce(1U);
                // LOGERROR("[CMD] emergency stop!");
            }
            else // 当前为停止状态
            {
                // 停止 -> 就绪
                robot_state = ROBOT_READY;
                // 恢复所有模块到正常工作模式（根据实际定义补充）
                shoot_cmd_send.shoot_mode = SHOOT_ON;
                // LOGINFO("[CMD] reinstate, robot ready");
            }
        }
    }
    // 更新上一次按钮状态，用于下一周期边沿检测
    last_button_state = cur_button_state;
#endif // DEBUG
}

static int16_t sat_i16(float v)
{
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)v;
}

/* 暂存 -> 0x312 运动包 */
static void BuildMotionPacket(void)
{
    chassis_tx_motion.vx_mmps = sat_i16(chassis_cmd_1send.vx * (1.0f / 6.0f));
    chassis_tx_motion.vy_mmps = sat_i16(chassis_cmd_1send.vy * (1.0f / 6.0f));
    chassis_tx_motion.wz_mrads = sat_i16(chassis_cmd_2send.wz * 1000.0f);
    chassis_tx_motion.flags = 0U;
    /* 遥控/RS 硬停走 ZERO_FORCE, 与故障急停 ESTOP/DEAD 区分开:
     * ZERO_FORCE 只表示"请求零力停机", ESTOP 才是显式急停锁存。 */
    if (chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE)
        chassis_tx_motion.flags |= CHASSIS_MOTION_ZERO_FORCE;
    if (chassis_cmd_send.estop)
        chassis_tx_motion.flags |= CHASSIS_MOTION_ESTOP;
    if (chassis_jump_request)
        chassis_tx_motion.flags |= CHASSIS_MOTION_JUMP_REQ;
    if (chassis_jump_enable)
        chassis_tx_motion.flags |= CHASSIS_MOTION_JUMP_EN;
    if (chassis_recovery_request)
        chassis_tx_motion.flags |= CHASSIS_MOTION_RECOVERY_REQ;
    if (chassis_step_request)
        chassis_tx_motion.flags |= CHASSIS_MOTION_STEP_REQ;
    chassis_tx_motion.seq = chassis_tx_seq++;
}

/* 暂存 -> 0x313 航向/模式包 */
static void BuildHeadingPacket(void)
{
    chassis_tx_heading.yaw_rel_cdeg = sat_i16(chassis_cmd_2send.offset_angle_deg * 100.0f);
    chassis_tx_heading.work_mode = chassis_work_mode_req;
    chassis_tx_heading.chassis_mode = chassis_cmd_3send.chassis_mode;
    chassis_tx_heading.reserved = 0U;
    chassis_tx_heading.flags = 0U;
    if (chassis_cmd_3send.supercap_enable)
        chassis_tx_heading.flags |= CHASSIS_HEADING_SUPERCAP;
    if (chassis_cmd_3send.ui_init_enable)
        chassis_tx_heading.flags |= CHASSIS_HEADING_UI_INIT;
    if (chassis_cmd_3send.leg_switch)
        chassis_tx_heading.flags |= CHASSIS_HEADING_LEG_SWITCH;
    if (chassis_cmd_3send.reverse_flag)
        chassis_tx_heading.flags |= CHASSIS_HEADING_REVERSE;
    if (yaw_align_done)
        chassis_tx_heading.flags |= CHASSIS_HEADING_YAW_ALIGNED;
    chassis_tx_heading.leg_target_mm = sbus_leg_target_mm;
}

/* 暂存 -> 0x314 辅助包 */
static void BuildAuxPacket(void)
{
    float h = hang_height * 1000.0f;
    if (h < 0.0f) h = 0.0f;
    if (h > 65535.0f) h = 65535.0f;
    chassis_tx_aux.friction_mode = (friction_mode_e)chassis_cmd_3send.friction_mode;
    chassis_tx_aux.peek_mode = chassis_cmd_3send.peek_mode;
    chassis_tx_aux.bullet_speed = shoot_cmd_send.bullet_speed;
    chassis_tx_aux.reserved = 0U;
    chassis_tx_aux.power_limit_w = chassis_cmd_send.chassis_power_limit;
    chassis_tx_aux.hang_height_mm = (uint16_t)(h + 0.5f);
}

void chassisCANSendCommands()
{
#ifdef GIMBAL_BOARD
    static uint8_t div;
    /* 运动包 0x312/0x313: 200 Hz (电机任务 1 kHz 的 1/5) */
    if (++div < 5U)
        return;
    div = 0U;
    SplitChassisCommands();
    BuildMotionPacket();
    CANCommSend(cmd_can_comm1, (void *)&chassis_tx_motion, CAN_DATA_MIXED);
#endif
}
uint8_t rc_flag=0;
/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
    /* 每拍先清自瞄速度/加速度前馈; 只有视觉目标有效时下面才重新填入 */
    gimbal_cmd_send.yaw_vel = 0.0f;
    gimbal_cmd_send.yaw_acc = 0.0f;
    gimbal_cmd_send.pitch_vel = 0.0f;
    gimbal_cmd_send.pitch_acc = 0.0f;
    // 从其他应用获取回传数据
#ifdef GIMBAL_BOARD
    /* 底盘反馈 (0x311/0x315/0x316)。任一路有更新即刷新看门狗; 超时 200ms
     * 清零三路反馈, 避免陈旧的 STATUS/YAW_ALIGN_REQ 或 pitch_rate 驱动幻影
     * 指令。云台板本身不因此失能, 继续单独工作。 */
    {
        uint8_t fresh = 0U;
        if (CANCommGet(cmd_can_comm1, CAN_DATA_MIXED, &g_chassis_fb_state))
            fresh = 1U;
        if (CANCommGet(cmd_can_comm2, CAN_DATA_MIXED, &g_chassis_fb_leg))
            fresh = 1U;
        if (CANCommGet(cmd_can_comm3, CAN_DATA_MIXED, &g_chassis_fb_status))
            fresh = 1U;
        if (fresh)
            chassis_fb_last_ms = HAL_GetTick();
        if ((uint32_t)(HAL_GetTick() - chassis_fb_last_ms) > CHASSIS_FB_TIMEOUT_MS)
        {
            memset(&g_chassis_fb_state, 0, sizeof(g_chassis_fb_state));
            memset(&g_chassis_fb_leg, 0, sizeof(g_chassis_fb_leg));
            memset(&g_chassis_fb_status, 0, sizeof(g_chassis_fb_status));
        }
    }
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    //flag = ~flag;
    delayed_total_yaw = BUFUpdata(buffer_delay_yaw, gimbal_fetch_data.gimbal_imu_data.YawTotalAngle, 10);
    aligned_total_yaw = BUFUpdata(buffer_yaw, gimbal_fetch_data.gimbal_imu_data.YawTotalAngle, 20);
    aligned_total_pitch = BUFUpdata(buffer_pitch, gimbal_fetch_data.gimbal_imu_data.Pitch, 10);
    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    
    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试还是键鼠
    // 安全兜底: 遥控器离线(未接/丢帧)时所有执行机构强制停止, 不进入 GYRO/发射。
    if (!RemoteControlIsOnline())
    {
        rc_flag = 0;
        CmdApplyZeroForce(1U);
#ifdef SBUS
        RcSbusResetState();
#endif
    }
    else
    {
    #if defined(SBUS)
        /* SBUS 只有摇杆/开关, 不使用键鼠路径 */
        RemoteControlSet();
    #elif defined(DBUS)
        if (switch_is_down(rc_data[TEMP].rc.switch_left) || switch_is_mid(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下],遥控器控制
            RemoteControlSet();
        else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
            MouseKeySet();
    #endif // DEBUG
    #ifdef USART_VT13
        if(rc_data[TEMP].rc.switch_m==2&&rc_data[TEMP].rc.button_l==1)
        {
            rc_flag=0;
        }
        if(rc_data[TEMP].rc.switch_m==0&&rc_data[TEMP].rc.button_l==1)
        {
            rc_flag=1;
        }
        if (rc_flag==0) // 遥控器左侧开关状态为[下],遥控器控制
            RemoteControlSet();
        else if (rc_flag==1) // 遥控器左侧开关状态为[上],键盘控制
            MouseKeySet();
    #endif // DEBUG
    }
    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况
#if defined(GIMBAL_BOARD) && GIMBAL_DEBUG_ENABLE
    /* 调试辨识通道: USB 有有效目标时仅放行云台, 底盘/发射仍保持停止.
     * 必须放在 EmergencyHandler 之后, 否则遥控离线时会被 CmdApplyZeroForce
     * 覆盖回 ZERO_FORCE (旧位置导致文本 yaw,pitch 目标完全不动). */
    if (!vision_recv_data->estop)
    {
        float usb_yaw_deg, usb_pitch_deg;
        if (VisionUsbGimbalTargetActive(&usb_yaw_deg, &usb_pitch_deg))
        {
            float yv, ya, pv, pa;
            VisionUsbGimbalTargetFeedforward(&yv, &ya, &pv, &pa);
            gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
            gimbal_cmd_send.yaw = YawTargetNearCurrent(usb_yaw_deg);
            gimbal_cmd_send.pitch = usb_pitch_deg;
            gimbal_cmd_send.yaw_vel = yv;
            gimbal_cmd_send.yaw_acc = ya;
            gimbal_cmd_send.pitch_vel = pv;
            gimbal_cmd_send.pitch_acc = pa;
        }
    }
#endif
    /* 发射总使能跟随就绪状态: USART_VT13 初始化时 shoot_mode 静态值为
     * SHOOT_OFF, 原先只有切换过一次暂停键才会变 ON, 导致拨盘/摩擦轮
     * 始终被 ShootTask 当成 SHOOT_OFF 停用。遥控离线时仍由上面的离线
     * 分支强制 SHOOT_OFF。 */
    if (!RemoteControlIsOnline())
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
    else if (robot_state == ROBOT_READY)
        shoot_cmd_send.shoot_mode = SHOOT_ON;
    /* 底盘进入 Recovery: 云台不用 IMU 反馈, 改为电机编码器保持
     * yaw 就近 0°/±180°, pitch 保持进入时电机位置。 */
    if (RemoteControlIsOnline() && robot_state == ROBOT_READY &&
        g_chassis_fb_status.mode == CHASSIS_STATUS_MODE_RECOVERY &&
        gimbal_cmd_send.gimbal_mode != GIMBAL_ZERO_FORCE)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_RECOVERY_MODE;
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.Pitch;
    }
    RecoveryYawFront();  /* 倒地恢复 YawFront: 底盘请求 -> 云台 yaw 朝前/朝后 */

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef GIMBAL_BOARD
    /* 模式包 0x314/0x317: 50 Hz (本任务 200 Hz 的 1/4) */
    {
        static uint8_t div;
        if (++div >= 4U)
        {
            div = 0U;
            chassis_cmd_3send.reverse_flag = reverse_flag;
            BuildHeadingPacket();
            BuildAuxPacket();
            CANCommSend(cmd_can_comm2, (void *)&chassis_tx_heading, CAN_DATA_MIXED);
            CANCommSend(cmd_can_comm3, (void *)&chassis_tx_aux, CAN_DATA_MIXED);
        }
    }
#endif // GIMBAL_BOARD
    
    // 发送给其他应用的控制消息
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
    VisionSend();
}
void RobotCMD_GetDebugStatus(RobotCmdDebug_s *out)
{
    if (out == 0)
        return;
    memset(out, 0, sizeof(*out));
    out->online = RemoteControlIsOnline() ? 1U : 0U;
    out->robot_state = (uint8_t)robot_state;
#if defined(SBUS)
    if (rc_data != 0)
    {
        out->sd_now = RcSbusSdState(rc_data[TEMP].rc.a[8]);
        out->sd_last = sbus_sd_last;
        out->sd_init = sbus_sd_initialized;
    }
    out->recovery_pulse = sbus_recovery_pulse;
    out->step_pulse = sbus_step_pulse;
    out->leg_target_mm = sbus_leg_target_mm;
#endif
    out->recovery_request = chassis_recovery_request;
    out->step_request = chassis_step_request;
#ifdef GIMBAL_BOARD
    out->tx_motion_flags = chassis_tx_motion.flags;
#endif
}
