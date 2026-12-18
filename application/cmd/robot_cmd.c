// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "buffer.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h>

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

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

/* 底盘俯仰角速度 (rad/s, 抬头为正), 供云台 pitch 速度前馈补偿基座振荡 */
float RobotCMD_GetChassisPitchRate(void)
{
    return (float)g_chassis_fb_state.pitch_rate_mrads * 0.001f;
}

/* 工作模式请求 (0 Depart / 1 Follow / 2 Gyro), 由操作手通道自行置位 */
volatile uint8_t chassis_work_mode_req = 0U;
/* 手动跳跃请求/使能 (13.8), 上升沿由底盘状态机消费 */
volatile uint8_t chassis_jump_request = 0U;
volatile uint8_t chassis_jump_enable = 0U;

/* 发送前的暂存 (不是 CAN 包; 打包时再拆成 8 字节协议包) */
typedef struct { float vx, vy; } CmdStagingMotion;
typedef struct { float wz; float offset_angle_deg; } CmdStagingHeading;
typedef struct
{
    uint8_t chassis_mode, leg_mode, supercap_enable, ui_init_enable;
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
static Vision_Send_s vision_send_data;  // 视觉发送数据
static Nav_Recv_s *nav_recv_data;

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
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
void syncWithVisionSystem()
{
    // aligned_total_yaw = BUFUpdata(buffer_yaw, gimbal_fetch_data.gimbal_imu_data.YawTotalAngle, 1);
    // aligned_total_pitch = BUFUpdata(buffer_pitch, gimbal_fetch_data.gimbal_imu_data.Roll, 1);
}

void RobotCMDInit()
{
    USART_H7_SetBaudRateOnly(&huart1,921600);
    rc_data = RemoteControlInit(&huart1); // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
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
    shoot_cmd_send.shoot_rate = 4;
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
    angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
#if YAW_ECD_GREATER_THAN_4096                               // 如果大于180度
    chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    chassis_cmd_send.offset_angle = chassis_cmd_send.offset_angle < 180 ? chassis_cmd_send.offset_angle : -(360 - chassis_cmd_send.offset_angle);
    chassis_cmd_send.offset_angle = chassis_cmd_send.offset_angle > -180 ? chassis_cmd_send.offset_angle : (360 + chassis_cmd_send.offset_angle);
#else // 小于180度
    if (angle > YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
#endif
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
        {
            yaw_align_done = 1U;
            gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        }
        else
        {
            yaw_align_done = 0U;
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

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static uint8_t gimbal_flag=0,vision_flag=0;
static void RemoteControlSet()
{
    // 控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
#ifdef DBUS
    if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 左侧开关状态[下],底盘和云台分离,底盘保持不转动
    {
        nav_recv_data->vx = 0;
        nav_recv_data->vy = 0;
        nav_recv_data->wz = 0;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }else
    if (switch_is_mid(rc_data[TEMP].rc.switch_left)  && (vision_recv_data->yaw || vision_recv_data->pitch)) // 左侧开关状态[中],导航模式 && (vision_recv_data->yaw || vision_recv_data->pitch)
    {
        //  待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
        // ...
        if(vision_recv_data->yaw < 180 &&
           vision_recv_data->pitch < 30 && 
           vision_recv_data->yaw > -180 && 
           vision_recv_data->pitch > -30) // 异常数据判断
        {
             // chassis_cmd_send.yaw = aligned_total_yaw + vision_recv_data->yaw;gimbal_fetch_data.gimbal_imu_data.YawTotalAngle
            gimbal_cmd_send.yaw = -vision_recv_data->yaw;
             //gimbal_cmd_send.pitch = aligned_total_pitch + vision_recv_data->pitch;-gimbal_fetch_data.gimbal_imu_data.Pitch  +
             gimbal_cmd_send.pitch = ( vision_recv_data->pitch);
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
    if (switch_is_down(rc_data[TEMP].rc.switch_left) || !vision_recv_data->yaw || !vision_recv_data->pitch)
    { // 按照摇杆的输出大小进行角度增量,增益系数需调整
        if(gimbal_cmd_send.yaw - delayed_total_yaw < 60 && gimbal_cmd_send.yaw - delayed_total_yaw > -60)
        {
            gimbal_cmd_send.yaw -= 0.005f * (float)rc_data[TEMP].rc.rocker_r_;
        }else
        if(gimbal_cmd_send.yaw - delayed_total_yaw > 60){
            gimbal_cmd_send.yaw = delayed_total_yaw + 60;
        }else{
            gimbal_cmd_send.yaw = delayed_total_yaw - 60;
        }
        gimbal_cmd_send.pitch += 0.001f * (float)rc_data[TEMP].rc.rocker_r1;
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
    if (vision_flag == 1  && (vision_recv_data->yaw || vision_recv_data->pitch)) // 左侧开关状态[中],导航模式 && (vision_recv_data->yaw || vision_recv_data->pitch)
    {
        //  待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
        // ...
        if(vision_recv_data->yaw < 180 &&
           vision_recv_data->pitch < 30 && 
           vision_recv_data->yaw > -180 && 
           vision_recv_data->pitch > -30) // 异常数据判断
        {
             // chassis_cmd_send.yaw = aligned_total_yaw + vision_recv_data->yaw;gimbal_fetch_data.gimbal_imu_data.YawTotalAngle
             gimbal_cmd_send.yaw = -vision_recv_data->yaw;
             //gimbal_cmd_send.pitch = aligned_total_pitch + vision_recv_data->pitch;-gimbal_fetch_data.gimbal_imu_data.Pitch  +
             gimbal_cmd_send.pitch = ( vision_recv_data->pitch);
             rnm = -vision_recv_data->pitch;
        }
    }
    if (rc_data[TEMP].rc.switch_m==2&&rc_data[TEMP].rc.button_l==1)
    { // 按照摇杆的输出大小进行角度增量,增益系数需调整
        gimbal_flag=0;
    }
    if (gimbal_flag==0 || !vision_recv_data->yaw || !vision_recv_data->pitch)
    { // 按照摇杆的输出大小进行角度增量,增益系数需调整
        if(gimbal_cmd_send.yaw - delayed_total_yaw < 60 && gimbal_cmd_send.yaw - delayed_total_yaw > -60)
        {
            gimbal_cmd_send.yaw += 0.005f * (float)rc_data[TEMP].rc.rocker_r_;
        }else
        if(gimbal_cmd_send.yaw - delayed_total_yaw > 60){
            gimbal_cmd_send.yaw = delayed_total_yaw + 60;
        }else{
            gimbal_cmd_send.yaw = delayed_total_yaw - 60;
        }
        gimbal_cmd_send.pitch += 0.001f * (float)rc_data[TEMP].rc.rocker_r1;
    }
#endif // DEBUG
    // 云台软件限位
    gimbal_cmd_send.pitch = gimbal_cmd_send.pitch > PITCH_MIN_ANGLE ? gimbal_cmd_send.pitch : PITCH_MIN_ANGLE;
    gimbal_cmd_send.pitch = gimbal_cmd_send.pitch < PITCH_MAX_ANGLE ? gimbal_cmd_send.pitch : PITCH_MAX_ANGLE;
    #ifdef DBUS
    
    // 底盘参数,目前没有加入小陀螺(调试似乎暂时没有必要),系数需要调整
    if(rc_data[TEMP].rc.rocker_l1 || rc_data[TEMP].rc.rocker_l_ || switch_is_down(rc_data[TEMP].rc.switch_left)){
        chassis_cmd_send.vx = + 26 * (float)rc_data[TEMP].rc.rocker_l_; // _水平方向
        chassis_cmd_send.vy = + 26 * (float)rc_data[TEMP].rc.rocker_l1; // 1数值方向
    }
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
    if ((rc_data[TEMP].rc.dial < -500||vision_recv_data->fire_tem==1)&&shoot_cmd_send.friction_mode==FRICTION_ON)
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,LOAD_BURSTFIRE
    #endif // DEBUG
    #ifdef USART_VT13
    
    // 底盘参数,目前没有加入小陀螺(调试似乎暂时没有必要),系数需要调整
    chassis_cmd_send.vx = + 26 * (float)rc_data[TEMP].rc.rocker_l_; // _水平方向
    chassis_cmd_send.vy = + 26 * (float)rc_data[TEMP].rc.rocker_l1; // 1数值方向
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
    if ((rc_data[TEMP].rc.dial < -100||vision_recv_data->fire_tem==1)&&shoot_cmd_send.friction_mode==FRICTION_ON)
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
        gimbal_cmd_send.yaw += (float)rc_data[TEMP].mouse.x / 660 * 10; // 系数待测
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
    switch(rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 2) //腿模式
    {
        case 0:
            switch(rc_data[TEMP].key_count[KEY_PRESS][Key_X] % 2) //底盘模式
            {
                case 0:
                    chassis_cmd_3send.leg_mode = CHASSIS_HANGOFF;
                    chassis_cmd_3send.peek_mode = peek_none;
                    break;
                case 1:
                    chassis_cmd_3send.leg_mode = CHASSIS_HANG;
                    break;
                default:
                    break;
            }
            break;
        case 1:
            chassis_cmd_3send.leg_mode = CHASSIS_JUMP;
            break;
    }
    switch (rc_data[TEMP].mouse.press_r) // 右键设置自瞄
    {
        case 1:
            if(vision_recv_data->yaw < 180 &&
            vision_recv_data->pitch < 30 && 
            vision_recv_data->yaw > -180 && 
            vision_recv_data->pitch > -30) // 异常数据判断
            {
                // chassis_cmd_send.yaw = aligned_total_yaw + vision_recv_data->yaw;gimbal_fetch_data.gimbal_imu_data.YawTotalAngle
                gimbal_cmd_send.yaw = -vision_recv_data->yaw;
                //gimbal_cmd_send.pitch = aligned_total_pitch + vision_recv_data->pitch;-gimbal_fetch_data.gimbal_imu_data.Pitch  +
                gimbal_cmd_send.pitch = ( vision_recv_data->pitch);
                rnm = -vision_recv_data->pitch;
            }
            if(reverse_flag==0)
            {
                if (vision_recv_data->fire_tem==1&&shoot_cmd_send.friction_mode==FRICTION_ON)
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
#ifdef DBUS
    // 拨轮的向下拨超过一半进入急停模式.注意向打时下拨轮是正
    if (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP) // 还需添加重要应用和模块离线的判断
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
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
                gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
                chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
                shoot_cmd_send.shoot_mode = SHOOT_OFF;
                shoot_cmd_send.friction_mode = FRICTION_OFF;
                shoot_cmd_send.load_mode = LOAD_STOP;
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
    if (chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE)
        chassis_tx_motion.flags |= CHASSIS_MOTION_ESTOP | CHASSIS_MOTION_ZERO_FORCE;
    if (chassis_jump_request)
        chassis_tx_motion.flags |= CHASSIS_MOTION_JUMP_REQ;
    if (chassis_jump_enable)
        chassis_tx_motion.flags |= CHASSIS_MOTION_JUMP_EN;
    chassis_tx_motion.seq = chassis_tx_seq++;
}

/* 暂存 -> 0x313 航向/模式包 */
static void BuildHeadingPacket(void)
{
    chassis_tx_heading.yaw_rel_cdeg = sat_i16(chassis_cmd_2send.offset_angle_deg * 100.0f);
    chassis_tx_heading.work_mode = chassis_work_mode_req;
    chassis_tx_heading.chassis_mode = chassis_cmd_3send.chassis_mode;
    chassis_tx_heading.leg_mode = chassis_cmd_3send.leg_mode;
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
    chassis_tx_heading.reserved = 0U;
}

/* 暂存 -> 0x314 辅助包 */
static void BuildAuxPacket(void)
{
    float h = hang_height * 1000.0f;
    if (h < 0.0f) h = 0.0f;
    if (h > 65535.0f) h = 65535.0f;
    chassis_tx_aux.friction_mode = chassis_cmd_3send.friction_mode;
    chassis_tx_aux.peek_mode = chassis_cmd_3send.peek_mode;
    chassis_tx_aux.bullet_speed = (uint8_t)shoot_cmd_send.bullet_speed;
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
    // 从其他应用获取回传数据
#ifdef GIMBAL_BOARD
    /* 底盘反馈 (0x311/0x315/0x316/0x319) */
    CANCommGet(cmd_can_comm1, CAN_DATA_MIXED, &g_chassis_fb_state);
    CANCommGet(cmd_can_comm2, CAN_DATA_MIXED, &g_chassis_fb_leg);
    CANCommGet(cmd_can_comm3, CAN_DATA_MIXED, &g_chassis_fb_status);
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
    #ifdef DBUS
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
    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况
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