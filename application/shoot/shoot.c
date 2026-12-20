#include "shoot.h"
#include "shoot_internal.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "dmmotor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include <math.h>
#include <string.h>

/* 发射全局上下文, 与底盘 static Chassis_t chassis / 云台 static Gimbal_t gimbal 对齐 */
static Shoot_t shoot;
/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */

/* 云台板 CAN 分配:
 *   CAN1: yaw DM4310 (0x001/0x011) + 拨盘 DM2325 (0x003/0x002) + 上下板通信
 *   CAN2: pitch DM4310 (0x004/0x008)
 *   CAN3: 左摩擦轮 C620 ID2 + 右摩擦轮 C620 ID4
 */
#define SHOOT_FRICTION_LEFT_CAN_ID   2U
#define SHOOT_FRICTION_RIGHT_CAN_ID  4U
/* 拨盘电机 DM2325: 命令 CAN ID 0x003 / 反馈 (master) ID 0x002 */
#define SHOOT_LOADER_CAN_TX_ID   0x003U
#define SHOOT_LOADER_CAN_RX_ID   0x002U
#define SHOOT_LOADER_TORQUE_LIMIT_NM 2.0f /* 保守限幅, 待实测标定 (DM2325 峰值 5 N·m) */
#define SHOOT_RAD_PER_REV 6.283185307f /* 1 rev = 360 deg = 2π rad */

uint8_t Shoot_FrictionActive(void)
{
    return shoot.friction_active_flag;
}

/* 摩擦轮旧参数以转子 deg/s 给定 (原 M3508 speed_aps 单位)。
 * 摩擦轮 M3508 无减速箱 (DJI_GEARBOX_DIRECT, 减速比=1):
 *   speed_ref[rad/s] = rotor_deg_s * pi/180
 * 保留通用除法以兼容后续更换带减速箱的电机。 */
static float shoot_friction_speed_ref(float rotor_deg_s,
                                      const DJIMotorInstance *motor)
{
    const float deg_to_rad = 0.017453292519943295f;
    float ratio = DJIMotorOutputReductionRatio(motor);
    if (!isfinite(ratio) || ratio < 1.0e-3f)
        ratio = 1.0f;
    return rotor_deg_s * deg_to_rad / ratio;
}

void ShootInit()
{
    memset(&shoot, 0, sizeof(shoot));

    // 左摩擦轮 (M3508, C620, 电调 ID2) / 右摩擦轮 (电调 ID4), 均挂 CAN3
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
    friction_config.can_init_config.tx_id = SHOOT_FRICTION_LEFT_CAN_ID;
    shoot.friction_l = DJIMotorInit(&friction_config);
    if (shoot.friction_l != NULL)
        DJIMotorSetGearbox(shoot.friction_l, DJI_GEARBOX_DIRECT);

    friction_config.can_init_config.tx_id = SHOOT_FRICTION_RIGHT_CAN_ID; // 右摩擦轮 ID4
    /* 右摩擦轮发弹方向为负, 由 ShootTask 显式给负速度参考; 电机本身保持正向. */
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    shoot.friction_r = DJIMotorInit(&friction_config);
    if (shoot.friction_r != NULL)
        DJIMotorSetGearbox(shoot.friction_r, DJI_GEARBOX_DIRECT);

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
            /* 拨盘发弹方向为正: 正速度参考/正力矩 = 发弹方向. */
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
    };
    shoot.loader = DMMotorInit(&loader_config);
    if (shoot.loader != NULL)
    {
        DMMotorSetDMType(shoot.loader, DM2325);
        DMMotorSetTorqueConfig(shoot.loader, &loader_torque_cfg);
        DMMotorSetControlMode(shoot.loader, DM_CTRL_MIT);
        DMMotorSetRef(shoot.loader, 0.0f);
        DMMotorEnable(shoot.loader); /* 与原 DJI 一致: 初始化即使能, ShootTask 再按 shoot_mode 停/使能 */
    }

    shoot.shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot.shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot.chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    Shoot_t *s = &shoot;

    // 从cmd获取控制数据
    SubGetMessage(s->shoot_sub, &s->cmd_recv);
    SubGetMessage(s->chassis_feed_sub, (void *)&s->chassis_fetch_data);
    /* 摩擦轮运行状态 (指令开启或仍惯性旋转), 供云台板 INS 加速度滤波门控.
     * 200 deg/s 转子角速度阈值: 远低于正常发射转速, 但足以覆盖关轮后的惯性旋转. */
    {
        uint8_t cmd_on = (s->cmd_recv.shoot_mode != SHOOT_OFF &&
                          s->cmd_recv.friction_mode == FRICTION_ON);
        uint8_t spinning = 0;
        if (s->friction_l != NULL && fabsf(s->friction_l->measure.speed_aps) > 200.0f)
            spinning = 1;
        if (s->friction_r != NULL && fabsf(s->friction_r->measure.speed_aps) > 200.0f)
            spinning = 1;
        s->friction_active_flag = (cmd_on || spinning) ? 1U : 0U;
    }
    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (s->cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(s->friction_l);
        DJIMotorStop(s->friction_r);
        DMMotorStop(s->loader);
    }
    else // 恢复运行
    {
        DJIMotorEnable(s->friction_l);
        DJIMotorEnable(s->friction_r);
        DMMotorEnable(s->loader);
    }

    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    if (s->cmd_recv.friction_mode == FRICTION_ON)
    {
        switch (s->cmd_recv.load_mode)
        {
            // 停止拨盘
        case LOAD_STOP:
        // 单发(角度环)逻辑本项目不用, 按停止处理
        case LOAD_1_BULLET:
            DMMotorOuterLoop(s->loader, SPEED_LOOP); // 切换到速度环
            DMMotorSetRef(s->loader, 0.0f);          // 同时设定参考值为0,这样停止的速度最快
            break;
        // 三连发,如果不需要后续可能删除
        case LOAD_3_BULLET:
            DMMotorOuterLoop(s->loader, SPEED_LOOP);
            DMMotorSetRef(s->loader,
                s->cmd_recv.shoot_rate * SHOOT_RAD_PER_REV * REDUCTION_RATIO_LOADER / 8.0f);
            break;
        // 连发模式,对速度闭环,射频后续修改为可变,目前固定为1Hz
        case LOAD_BURSTFIRE:
            DMMotorOuterLoop(s->loader, SPEED_LOOP);
            DMMotorSetRef(s->loader,
                s->cmd_recv.shoot_rate * SHOOT_RAD_PER_REV * REDUCTION_RATIO_LOADER / 2.0f);
            // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(rad/s)
            break;
        // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
        // 也有可能需要从switch-case中独立出来
        case LOAD_REVERSE:
            DMMotorOuterLoop(s->loader, SPEED_LOOP);
            DMMotorSetRef(s->loader,
                -s->cmd_recv.shoot_rate * SHOOT_RAD_PER_REV * REDUCTION_RATIO_LOADER / 8.0f);
            // ...
            break;
        default:
            while (1)
                ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
        }
    }
    else
    {
        DMMotorOuterLoop(s->loader, SPEED_LOOP); // 切换到速度环
        DMMotorSetRef(s->loader, 0.0f);          // 同时设定参考值为0,这样停止的速度最快
    }
    // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    if (s->cmd_recv.friction_mode == FRICTION_ON)
    {
        // 根据收到的弹速设置设定摩擦轮电机参考值,需实测后填入
        float rotor_deg_s;
        switch (s->cmd_recv.bullet_speed)
        {
        /* 摩擦轮目标转速在上一版基础上整体减半, 降低噪声/振动。 */
        case SMALL_AMU_15:
            rotor_deg_s = 15000.0f;
            break;
        case SMALL_AMU_18:
            rotor_deg_s = 18000.0f;
            break;
        case SMALL_AMU_30:
            rotor_deg_s = 30000.0f;
            break;
        default: // 当前为了调试设定的默认值,因为还没有加入裁判系统无法读取弹速.
            rotor_deg_s = 36000.0f;
            break;
        }
        /* 发弹方向约定: 左轮为正, 右轮为负 (两轮反向夹弹). */
        DJIMotorSetRef(s->friction_l,
                       shoot_friction_speed_ref(rotor_deg_s, s->friction_l));
        DJIMotorSetRef(s->friction_r,
                       -shoot_friction_speed_ref(rotor_deg_s, s->friction_r));
    }
    else // 关闭摩擦轮
    {
        /* 不能只把速度环参考设 0 继续使能: 速度环/电流环在零速附近会因编码器
         * 噪声反复输出小电流导致嗡嗡响。直接 MOTOR_STOP 让 C620 输出零电流,
         * 下次 FRICTION_ON 时顶部会重新 DJIMotorEnable。 */
        DJIMotorStop(s->friction_l);
        DJIMotorStop(s->friction_r);
        DJIMotorSetRef(s->friction_l, 0);
        DJIMotorSetRef(s->friction_r, 0);
    }

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    s->feedback_data.shoot_mode = s->cmd_recv.shoot_mode;
    s->feedback_data.load_mode = s->cmd_recv.load_mode;
    PubPushMessage(s->shoot_pub, (void *)&s->feedback_data);
}
