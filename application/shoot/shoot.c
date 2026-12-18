#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "dmmotor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include <math.h>
/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r; // 摩擦轮 (M3508)
static DMMotorInstance *loader;                   // 拨盘电机 (DM2325, MIT 力矩模式)

/* 拨盘电机 DM2325: 命令 CAN ID 0x173 / 反馈 (master) ID 0x273 */
#define SHOOT_LOADER_CAN_TX_ID   0x173U
#define SHOOT_LOADER_CAN_RX_ID   0x273U
#define SHOOT_LOADER_TORQUE_LIMIT_NM 2.0f /* 保守限幅, 待实测标定 (DM2325 峰值 5 N·m) */
#define SHOOT_RAD_PER_REV 6.283185307f /* 1 rev = 360 deg = 2π rad */
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等
static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息
/* 摩擦轮是否在转: 指令开启 或 轮子仍在惯性旋转 (speed_aps 为转子 deg/s) */
static volatile uint8_t friction_active_flag = 0;

uint8_t Shoot_FrictionActive(void)
{
    return friction_active_flag;
}

void ShootInit()
{
    // 左摩擦轮 (M3508, C620) 挂 CAN3, 与 pitch/拨盘分总线降低负载
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan3,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 20, // 20
                .Ki = 0, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
                .MaxOut_ = -15000,
                .DeadBand = 0
            },
            .current_PID = { 
                .Kp = 1.1, // 0.7
                .Ki = 0.01, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
                .MaxOut_ = -15000
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 2,
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 1; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);

    // 拨盘电机: DM2325 (MIT 力矩模式, 复用 DM 电机模块; 只用速度环, 单发角度环不用)
    const DMMotor_Torque_Config_s loader_torque_cfg = {
        .torque_limit = SHOOT_LOADER_TORQUE_LIMIT_NM,
        .stopped_speed = 0.05f,
    };
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan1, /* 与原 M2006 拨盘同总线; TODO: 上电抓包确认 */
            .tx_id = SHOOT_LOADER_CAN_TX_ID,
            .rx_id = SHOOT_LOADER_CAN_RX_ID,
        },
        .controller_param_init_config = {
            /* DM 模块 PID 单位: 速度环 rad/s → N·m.
             * 保守初值, 待拨盘实测/辨识后标定. */
            .speed_PID = {
                .Kp = 0.5f,
                .Ki = 1.0f,
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 1.5f,
                .MaxOut = SHOOT_LOADER_TORQUE_LIMIT_NM,
                .MaxOut_ = -SHOOT_LOADER_TORQUE_LIMIT_NM
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
    };
    loader = DMMotorInit(&loader_config);
    if (loader != NULL)
    {
        DMMotorSetDMType(loader, DM2325);
        DMMotorSetTorqueConfig(loader, &loader_torque_cfg);
        DMMotorSetControlMode(loader, DM_CTRL_MIT);
        DMMotorSetRef(loader, 0.0f);
        DMMotorEnable(loader); /* 与原 DJI 一致: 初始化即使能, ShootTask 再按 shoot_mode 停/使能 */
    }

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
    /* 摩擦轮运行状态 (指令开启或仍惯性旋转), 供云台板 INS 加速度滤波门控.
     * 200 deg/s 转子角速度阈值: 远低于正常发射转速, 但足以覆盖关轮后的惯性旋转. */
    {
        uint8_t cmd_on = (shoot_cmd_recv.shoot_mode != SHOOT_OFF &&
                          shoot_cmd_recv.friction_mode == FRICTION_ON);
        uint8_t spinning = 0;
        if (friction_l != NULL && fabsf(friction_l->measure.speed_aps) > 200.0f)
            spinning = 1;
        if (friction_r != NULL && fabsf(friction_r->measure.speed_aps) > 200.0f)
            spinning = 1;
        friction_active_flag = (cmd_on || spinning) ? 1U : 0U;
    }
    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DMMotorStop(loader);
    }
    else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        DMMotorEnable(loader);
    }

    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        switch (shoot_cmd_recv.load_mode)
        {
            // 停止拨盘
        case LOAD_STOP:
        // 单发(角度环)逻辑本项目不用, 按停止处理
        case LOAD_1_BULLET:
            DMMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
            DMMotorSetRef(loader, 0.0f);          // 同时设定参考值为0,这样停止的速度最快
            break;
        // 三连发,如果不需要后续可能删除
        case LOAD_3_BULLET:
            DMMotorOuterLoop(loader, SPEED_LOOP);
            DMMotorSetRef(loader,
                shoot_cmd_recv.shoot_rate * SHOOT_RAD_PER_REV * REDUCTION_RATIO_LOADER / 8.0f);
            break;
        // 连发模式,对速度闭环,射频后续修改为可变,目前固定为1Hz
        case LOAD_BURSTFIRE:
            DMMotorOuterLoop(loader, SPEED_LOOP);
            DMMotorSetRef(loader,
                shoot_cmd_recv.shoot_rate * SHOOT_RAD_PER_REV * REDUCTION_RATIO_LOADER / 2.0f);
            // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(rad/s)
            break;
        // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
        // 也有可能需要从switch-case中独立出来
        case LOAD_REVERSE:
            DMMotorOuterLoop(loader, SPEED_LOOP);
            DMMotorSetRef(loader,
                -shoot_cmd_recv.shoot_rate * SHOOT_RAD_PER_REV * REDUCTION_RATIO_LOADER / 8.0f);
            // ...
            break;
        default:
            while (1)
                ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
        }
    }else
    {
            DMMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
            DMMotorSetRef(loader, 0.0f);          // 同时设定参考值为0,这样停止的速度最快
    }
    // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        // 根据收到的弹速设置设定摩擦轮电机参考值,需实测后填入
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            DJIMotorSetRef(friction_l, 30000);
            DJIMotorSetRef(friction_r, 30000);
            break;
        case SMALL_AMU_18:
            DJIMotorSetRef(friction_l, 36000);
            DJIMotorSetRef(friction_r, 36000);
            break;
        case SMALL_AMU_30:
            DJIMotorSetRef(friction_l, 60000);
            DJIMotorSetRef(friction_r, 60000);
            break;
        default: // 当前为了调试设定的默认值4000,因为还没有加入裁判系统无法读取弹速.
            DJIMotorSetRef(friction_l, 36000);
            DJIMotorSetRef(friction_r, 36000);
            break;
        }
    }
    else // 关闭摩擦轮
    {
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
    }

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    shoot_feedback_data.shoot_mode = shoot_cmd_recv.shoot_mode;
    shoot_feedback_data.load_mode = shoot_cmd_recv.load_mode;
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}