#include "dji_motor.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

static uint8_t idx = 0; // register idx,是该文件的全局电机索引,在注册时使用
/* DJI电机的实例,此处仅保存指针,内存的分配将通过电机实例初始化时通过malloc()进行 */
static DJIMotorInstance *dji_motor_instance[DJI_MOTOR_CNT] = {NULL}; // 会在control任务中遍历该指针数组进行pid计算


#ifdef FDCAN
static CANInstance sender_assignment[9] = {
    [0] = {.can_handle = &hfdcan1, .txconf.Identifier = 0x1ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [1] = {.can_handle = &hfdcan1, .txconf.Identifier = 0x200, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [2] = {.can_handle = &hfdcan1, .txconf.Identifier = 0x2ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [3] = {.can_handle = &hfdcan2, .txconf.Identifier = 0x1ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [4] = {.can_handle = &hfdcan2, .txconf.Identifier = 0x200, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [5] = {.can_handle = &hfdcan2, .txconf.Identifier = 0x2ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [6] = {.can_handle = &hfdcan3, .txconf.Identifier = 0x1ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [7] = {.can_handle = &hfdcan3, .txconf.Identifier = 0x200, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [8] = {.can_handle = &hfdcan3, .txconf.Identifier = 0x2ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
};

#else

/**
 * @brief 由于DJI电机发送以四个一组的形式进行,故对其进行特殊处理,用6个(2can*3group)can_instance专门负责发送
 *        该变量将在 DJIMotorControl() 中使用,分组在 MotorSenderGrouping()中进行
 *
 * @note  因为只用于发送,所以不需要在bsp_can中注册
 *
 * C610(m2006)/C620(m3508):0x1ff,0x200;
 * GM6020:0x1ff,0x2ff
 * 反馈(rx_id): GM6020: 0x204+id ; C610/C620: 0x200+id
 * can1: [0]:0x1FF,[1]:0x200,[2]:0x2FF
 * can2: [3]:0x1FF,[4]:0x200,[5]:0x2FF
 */
static CANInstance sender_assignment[6] = {
    [0] = {.can_handle = &hcan1, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [1] = {.can_handle = &hcan1, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [2] = {.can_handle = &hcan1, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [3] = {.can_handle = &hcan2, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [4] = {.can_handle = &hcan2, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [5] = {.can_handle = &hcan2, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
};

#endif

/**
 * @brief 6个用于确认是否有电机注册到sender_assignment中的标志位,防止发送空帧,此变量将在DJIMotorControl()使用
 *        flag的初始化在 MotorSenderGrouping()中进行
 */
static uint8_t sender_enable_flag[9] = {0};

/**
 * @brief 根据电调/拨码开关上的ID,根据说明书的默认id分配方式计算发送ID和接收ID,
 *        并对电机进行分组以便处理多电机控制命令
 */
static void MotorSenderGrouping(DJIMotorInstance *motor, CAN_Init_Config_s *config)
{
    uint8_t motor_id = config->tx_id - 1; // 下标从零开始,先减一方便赋值
    uint8_t motor_send_num;
    uint8_t motor_grouping;

    uint8_t grouping_offset;
    //通过CAN计算分组偏移量
    if(config->can_handle == &hcan1)
    {
        grouping_offset=0;
    }
    else if(config->can_handle == &hcan2)
    {
        grouping_offset=3;
    }
    else
    {
        grouping_offset=6;
    }

    switch (motor->motor_type)
    {
    case M2006:
    case M3508:
        if (motor_id < 4) // 根据ID分组
        {
            motor_send_num = motor_id;
            motor_grouping = grouping_offset + 1;
            
        }
        else
        {
            motor_send_num = motor_id - 4;
            motor_grouping = grouping_offset + 0;
        }

        // 计算接收id并设置分组发送id
        config->rx_id = 0x200 + motor_id + 1;   // 把ID+1,进行分组设置
        sender_enable_flag[motor_grouping] = 1; // 设置发送标志位,防止发送空帧
        motor->message_num = motor_send_num;
        motor->sender_group = motor_grouping;

        // 检查是否发生id冲突
        for (size_t i = 0; i < idx; ++i)
        {
            if (dji_motor_instance[i]->motor_can_instance->can_handle == config->can_handle && dji_motor_instance[i]->motor_can_instance->rx_id == config->rx_id)
            {
                LOGERROR("[dji_motor] ID crash. Check in debug mode, add dji_motor_instance to watch to get more information.");
                uint16_t can_bus = config->can_handle == &hcan1 ? 1 : 2;
                while (1) // 6020的id 1-4和2006/3508的id 5-8会发生冲突(若有注册,即1!5,2!6,3!7,4!8) (1!5!,LTC! (((不是)
                    LOGERROR("[dji_motor] id [%d], can_bus [%d]", config->rx_id, can_bus);
            }
        }
        break;

    case GM6020:
        if (motor_id < 4)
        {
            motor_send_num = motor_id;
            motor_grouping = grouping_offset + 0;
        }
        else
        {
            motor_send_num = motor_id - 4;
            motor_grouping = grouping_offset + 2;
        }

        config->rx_id = 0x204 + motor_id + 1;   // 把ID+1,进行分组设置
        sender_enable_flag[motor_grouping] = 1; // 只要有电机注册到这个分组,置为1;在发送函数中会通过此标志判断是否有电机注册
        motor->message_num = motor_send_num;
        motor->sender_group = motor_grouping;

        for (size_t i = 0; i < idx; ++i)
        {
            if (dji_motor_instance[i]->motor_can_instance->can_handle == config->can_handle && dji_motor_instance[i]->motor_can_instance->rx_id == config->rx_id)
            {
                LOGERROR("[dji_motor] ID crash. Check in debug mode, add dji_motor_instance to watch to get more information.");
                uint16_t can_bus = config->can_handle == &hcan1 ? 1 : 2;
                while (1) // 6020的id 1-4和2006/3508的id 5-8会发生冲突(若有注册,即1!5,2!6,3!7,4!8) (1!5!,LTC! (((不是)
                    LOGERROR("[dji_motor] id [%d], can_bus [%d]", config->rx_id, can_bus);
            }
        }
        break;

    default: // other motors should not be registered here
        while (1)
            LOGERROR("[dji_motor]You must not register other motors using the API of DJI motor."); // 其他电机不应该在这里注册
    }
}

/**
 * @todo  是否可以简化多圈角度的计算？
 * @brief 根据返回的can_instance对反馈报文进行解析
 *
 * @param _instance 收到数据的instance,通过遍历与所有电机进行对比以选择正确的实例
 */
static void DecodeDJIMotor(CANInstance *_instance)
{
    // 这里对can instance的id进行了强制转换,从而获得电机的instance实例地址
    // _instance指针指向的id是对应电机instance的地址,通过强制转换为电机instance的指针,再通过->运算符访问电机的成员motor_measure,最后取地址获得指针
    uint8_t *rxbuff = _instance->rx_buff;
    DJIMotorInstance *motor = (DJIMotorInstance *)_instance->id;
    DJI_Motor_Measure_s *measure = &motor->measure; // measure要多次使用,保存指针减小访存开销

    DaemonReload(motor->daemon);
    motor->dt = DWT_GetDeltaT(&motor->feed_cnt);

    // 解析数据并对电流和速度进行滤波,电机的反馈报文具体格式见电机说明手册
    measure->last_ecd = measure->ecd;
    measure->ecd = ((uint16_t)rxbuff[0]) << 8 | rxbuff[1];
    measure->angle_single_round = ECD_ANGLE_COEF_DJI * (float)measure->ecd;
    measure->speed_aps = (1.0f - SPEED_SMOOTH_COEF) * measure->speed_aps +
                         RPM_2_ANGLE_PER_SEC * SPEED_SMOOTH_COEF * (float)((int16_t)(rxbuff[2] << 8 | rxbuff[3]));
    measure->real_current = (1.0f - CURRENT_SMOOTH_COEF) * measure->real_current +
                            CURRENT_SMOOTH_COEF * (float)((int16_t)(rxbuff[4] << 8 | rxbuff[5]));
    measure->temperature = rxbuff[6];

    // 多圈角度计算,前提是假设两次采样间电机转过的角度小于180°,自己画个图就清楚计算过程了
    if (measure->ecd - measure->last_ecd > 4096)
        measure->total_round--;
    else if (measure->ecd - measure->last_ecd < -4096)
        measure->total_round++;
    measure->total_angle = measure->total_round * 360 + measure->angle_single_round;
}

static void DJIMotorLostCallback(void *motor_ptr)
{
    DJIMotorInstance *motor = (DJIMotorInstance *)motor_ptr;
    uint16_t can_bus = (motor->motor_can_instance->can_handle == &hcan1 ? 1 : 2);
    LOGWARNING("[dji_motor] Motor lost, can bus [%d] , id [%d]", can_bus, motor->motor_can_instance->tx_id);
}

// 电机初始化,返回一个电机实例
DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config)
{
    DJIMotorInstance *instance = (DJIMotorInstance *)malloc(sizeof(DJIMotorInstance));
    memset(instance, 0, sizeof(DJIMotorInstance));

    // motor basic setting 电机基本设置
    instance->motor_type = config->motor_type;                         // 6020 or 2006 or 3508
    instance->motor_settings = config->controller_setting_init_config; // 正反转,闭环类型等

    // motor controller init 电机控制器初始化
    PIDInit(&instance->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&instance->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&instance->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    instance->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    instance->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    instance->motor_controller.current_feedforward_ptr = config->controller_param_init_config.current_feedforward_ptr;
    instance->motor_controller.speed_feedforward_ptr = config->controller_param_init_config.speed_feedforward_ptr;
    // 后续增加电机前馈控制器(速度和电流)

    // 电机分组,因为至多4个电机可以共用一帧CAN控制报文
    MotorSenderGrouping(instance, &config->can_init_config);

    // 注册电机到CAN总线
    config->can_init_config.can_module_callback = DecodeDJIMotor; // set callback
    config->can_init_config.id = instance;                        // set id,eq to address(it is identity)
    instance->motor_can_instance = CANRegister(&config->can_init_config);

    // 注册守护线程
    Daemon_Init_Config_s daemon_config = {
        .callback = DJIMotorLostCallback,
        .owner_id = instance,
        .reload_count = 2, // 20ms未收到数据则丢失
    };
    instance->daemon = DaemonRegister(&daemon_config);

    DJIMotorEnable(instance);
    dji_motor_instance[idx++] = instance;
    return instance;
}

/* 电流只能通过电机自带传感器监测,后续考虑加入力矩传感器应变片等 */
void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type)
{
    if (loop == ANGLE_LOOP)
        motor->motor_settings.angle_feedback_source = type;
    else if (loop == SPEED_LOOP)
        motor->motor_settings.speed_feedback_source = type;
    else
        LOGERROR("[dji_motor] loop type error, check memory access and func param"); // 检查是否传入了正确的LOOP类型,或发生了指针越界
}

void DJIMotorStop(DJIMotorInstance *motor)
{
    motor->stop_flag = MOTOR_STOP;
    motor->speed_loop_hold = 0.0f;
    motor->speed_loop_initialized = 0U;
}

void DJIMotorEnable(DJIMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

void DJIMotorEnablePower(DJIMotorInstance *motor)
{
    motor->stop_flag = MOTOR_POWER;
}

/* ---------------- 减速箱 / 力矩换算 ---------------- */

/* 摩擦前馈增益: 近零速保持 0.35 防低速极限环, 中高速 (小陀螺轮速 ~8rad/s)
 * 逐渐升到 1.0 做足左右轮不对称阻力补偿, 避免旋转偏心。 */
static float friction_ff_gain(float speed_abs)
{
    if (!isfinite(speed_abs) || speed_abs <= 0.5f)
        return 0.35f;
    if (speed_abs >= 2.0f)
        return 1.0f;
    return 0.35f + 0.65f * (speed_abs - 0.5f) / 1.5f;
}

void DJIMotorSetFrictionFF(DJIMotorInstance *motor, const DJI_FrictionFF_s *ff)
{
    if (!motor || !ff)
        return;
    motor->friction_ff = *ff;
    motor->friction_ff_enable = 1U;
}

void DJIMotorSetGearbox(DJIMotorInstance *motor, DJI_Gearbox_e gearbox)
{
    if (!motor)
        return;
    if (gearbox == DJI_GEARBOX_NEW)
        motor->gearbox = DJI_GEARBOX_NEW;
    else if (gearbox == DJI_GEARBOX_DIRECT)
        motor->gearbox = DJI_GEARBOX_DIRECT;
    else
        motor->gearbox = DJI_GEARBOX_ORIGINAL;
}

float DJIMotorOutputReductionRatio(const DJIMotorInstance *motor)
{
    if (!motor || motor->motor_type != M3508)
        return 1.0f;
    if (motor->gearbox == DJI_GEARBOX_DIRECT)
        return 1.0f;
    return motor->gearbox == DJI_GEARBOX_NEW ? DJI_M3508_NEW_RATIO : DJI_M3508_OLD_RATIO;
}

float DJIMotorMaxTorqueNm(const DJIMotorInstance *motor)
{
    if (!motor || motor->motor_type != M3508)
        return 0.0f;
    if (motor->gearbox == DJI_GEARBOX_DIRECT)
        return DJI_M3508_DIRECT_MAX_TORQUE_NM;
    return motor->gearbox == DJI_GEARBOX_NEW ? DJI_M3508_NEW_MAX_TORQUE_NM
                                             : DJI_M3508_OLD_MAX_TORQUE_NM;
}

float DJIMotorCurrentCommandToRotorTorqueNm(const DJIMotorInstance *motor, float command)
{
    if (!motor || motor->motor_type != M3508 || !isfinite(command))
        return 0.0f;
    return command * (DJI_M3508_CURRENT_MAX_A / DJI_M3508_CURRENT_CMD_MAX) *
           DJI_M3508_ROTOR_KT_NM_PER_A;
}

float DJIMotorCurrentCommandToOutputTorqueNm(const DJIMotorInstance *motor, float command)
{
    return DJIMotorCurrentCommandToRotorTorqueNm(motor, command) *
           DJIMotorOutputReductionRatio(motor);
}

float DJIMotorOutputTorqueToCurrentCommand(const DJIMotorInstance *motor, float torque_nm)
{
    float kt_output;
    if (!motor || motor->motor_type != M3508 || !isfinite(torque_nm))
        return 0.0f;
    kt_output = DJI_M3508_ROTOR_KT_NM_PER_A * DJIMotorOutputReductionRatio(motor);
    if (kt_output <= 0.0f)
        return 0.0f;
    return torque_nm / kt_output *
           (DJI_M3508_CURRENT_CMD_MAX / DJI_M3508_CURRENT_MAX_A);
}

void DJIMotorSetTorque(DJIMotorInstance *motor, float torque_nm)
{
    float limit, cmd;
    if (!motor)
        return;
    limit = DJIMotorMaxTorqueNm(motor);
    if (limit <= 0.0f || !isfinite(torque_nm))
        return;
    LIMIT_MIN_MAX(torque_nm, -limit, limit);
    /* Stribeck 摩擦前馈: 直接力矩模式绕过了速度环, 速度环里的摩擦补偿
     * 不会生效。左轮前进方向静摩擦约 0.5 N·m, 起身 0.6~0.7 N·m 的轮矩
     * 被吃掉后左轮几乎不转 (实测 w_l≈0, w_r=3.3 rad/s) → 车体偏航。
     * 这里按同一套辨识参数补上; 0.35 系数与速度环一致, 防止近零速极限环。 */
    if (motor->friction_ff_enable && motor->motor_type == M3508)
    {
        float ratio = DJIMotorOutputReductionRatio(motor);
        float v, dir, a, c, fs, ws, b, ff;
        if (ratio < 1.0e-3f)
            ratio = 1.0f;
        v = motor->measure.speed_aps * 0.017453292519943295f / ratio;
        dir = (fabsf(v) > 0.2f) ? v : torque_nm;
        a = fabsf(v);
        if (dir >= 0.0f)
        {
            c = motor->friction_ff.c_pos;
            fs = motor->friction_ff.fs_pos;
            ws = motor->friction_ff.ws_pos;
            b = motor->friction_ff.b_pos;
        }
        else
        {
            c = motor->friction_ff.c_neg;
            fs = motor->friction_ff.fs_neg;
            ws = motor->friction_ff.ws_neg;
            b = motor->friction_ff.b_neg;
        }
        if (ws < 1.0e-3f)
            ws = 1.0e-3f;
        ff = c + (fs - c) * expf(-a / ws) + b * a;
        ff *= friction_ff_gain(a);
        if (dir < 0.0f)
            ff = -ff;
        torque_nm += ff;
        LIMIT_MIN_MAX(torque_nm, -limit, limit);
    }
    cmd = DJIMotorOutputTorqueToCurrentCommand(motor, torque_nm);
    LIMIT_MIN_MAX(cmd, -DJI_M3508_CURRENT_CMD_MAX, DJI_M3508_CURRENT_CMD_MAX);
    motor->torque_ref_nm = torque_nm;
    motor->set_value = (int16_t)cmd;
    motor->stop_flag = MOTOR_POWER;
}

/* 修改电机的实际闭环对象 */
void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop)
{
    motor->motor_settings.outer_loop_type = outer_loop;
}


// 设置参考值
void DJIMotorSetRef(DJIMotorInstance *motor, float ref)
{
    motor->motor_controller.pid_ref = ref;
}

void DJIMotorSetValue(DJIMotorInstance *motor, float ref)
{
    motor->set_value = ref;
}

/* 组内至少有一个电机在线(收到过反馈)时才发送该组报文。
 * 无电机/未上电时反复发帧没人 ACK, 会把总线打进 bus-off, 连累同总线其它设备。 */
static uint8_t DJISenderGroupOnline(uint8_t group)
{
    for (size_t i = 0; i < idx; ++i)
    {
        if (dji_motor_instance[i] == NULL || dji_motor_instance[i]->sender_group != group)
            continue;
        if (dji_motor_instance[i]->daemon != NULL &&
            DaemonIsOnline(dji_motor_instance[i]->daemon))
            return 1U;
    }
    return 0U;
}

// 为所有电机实例计算三环PID,发送控制报文
void DJIMotorControl()
{
    // 直接保存一次指针引用从而减小访存的开销,同样可以提高可读性
    uint8_t group, num; // 电机组号和组内编号
    int16_t set;        // 电机控制CAN发送设定值
    DJIMotorInstance *motor;
    Motor_Control_Setting_s *motor_setting; // 电机控制参数
    Motor_Controller_s *motor_controller;   // 电机控制器
    DJI_Motor_Measure_s *measure;           // 电机测量值
    float pid_measure, pid_ref;             // 电机PID测量值和设定值
    // 遍历所有电机实例,进行串级PID的计算并设置发送报文的值
    for (size_t i = 0; i < idx; ++i)
    { // 减小访存开销,先保存指针引用
        motor = dji_motor_instance[i];
        motor_setting = &motor->motor_settings;
        motor_controller = &motor->motor_controller;
        measure = &motor->measure;
        set = 0;

        if (motor->stop_flag != MOTOR_STOP)
        {
            if (motor->stop_flag == MOTOR_POWER)
            {
                // 直接输出: set_value 为 C620 力矩电流计数(由 DJIMotorSetTorque 换算)
                pid_ref = motor->set_value;
                LIMIT_MIN_MAX(pid_ref, -DJI_M3508_CURRENT_CMD_MAX, DJI_M3508_CURRENT_CMD_MAX);
                set = (int16_t)pid_ref;
            }
            else
            {
                pid_ref = motor_controller->pid_ref; // 保存设定值,防止motor_controller->pid_ref在计算过程中被修改
                if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
                    pid_ref *= -1; // 设置反转

                if (motor->motor_type == M2006 &&
                    motor_setting->outer_loop_type == SPEED_LOOP &&
                    motor_controller->current_PID.MaxOut == 7000)
                {
                    if (fabsf(measure->speed_aps - motor_controller->speed_PID.Last_Measure) > 2000.0f)
                        measure->speed_aps = motor_controller->speed_PID.Last_Measure * 0.5f;
                }

                // 计算位置环,只有启用位置环且外层闭环为位置时会计算速度环输出
                if ((motor_setting->close_loop_type & ANGLE_LOOP) && motor_setting->outer_loop_type == ANGLE_LOOP)
                {
                    if (motor_setting->angle_feedback_source == OTHER_FEED)
                        pid_measure = *motor_controller->other_angle_feedback_ptr;
                    else
                        pid_measure = measure->total_angle; // MOTOR_FEED,对total angle闭环,防止在边界处出现突跃
                    pid_ref = PIDCalculate(&motor_controller->angle_PID, pid_measure, pid_ref);
                }

                // 计算速度环,(外层闭环为速度或位置)且(启用速度环)时会计算速度环
                if ((motor_setting->close_loop_type & SPEED_LOOP) &&
                    (motor_setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
                {
                    /* 速度环 100Hz 抽帧 (ZZU 轮毂辨识结论): 轮毂静摩擦大, 1kHz
                     * 速度环会进入粘滑极限环. 两次速度更新之间保持上次力矩指令,
                     * 电流/力矩环仍按 1kHz 跟踪该指令. */
                    uint32_t now_ms = HAL_GetTick();
                    uint8_t speed_update = !motor->speed_loop_initialized ||
                        (uint32_t)(now_ms - motor->speed_loop_last_ms) >= DJI_SPEED_LOOP_PERIOD_MS;

                    if (speed_update)
                    {
                        float speed_ref = pid_ref;
                        motor->speed_loop_last_ms = now_ms;
                        motor->speed_loop_initialized = 1U;

                        if (motor_setting->feedforward_flag & SPEED_FEEDFORWARD)
                            speed_ref += *motor_controller->speed_feedforward_ptr;

                        if (motor_setting->speed_feedback_source == OTHER_FEED)
                            pid_measure = *motor_controller->other_speed_feedback_ptr;
                        else // MOTOR_FEED
                        {
                            if (motor->motor_type == M3508)
                            {
                                /* speed_aps 是转子 deg/s, 速度环统一用输出轴 rad/s */
                                float ratio = DJIMotorOutputReductionRatio(motor);
                                if (ratio < 1.0e-3f)
                                    ratio = 1.0f;
                                pid_measure = measure->speed_aps * 0.017453292519943295f / ratio;
                            }
                            else
                                pid_measure = measure->speed_aps;
                        }
                        {
                            float pid_out = PIDCalculateWithDt(
                                &motor_controller->speed_PID, pid_measure, speed_ref,
                                DJI_SPEED_LOOP_PERIOD_MS * 0.001f);
                            float ff = 0.0f;
                            if (motor->friction_ff_enable && motor->motor_type == M3508)
                            {
                                /* Stribeck 摩擦前馈: 方向优先用测量速度, 近零时用参考方向
                                 * (帮助突破静摩擦). */
                                float v = pid_measure;
                                float dir = (fabsf(v) > 0.2f) ? v : speed_ref;
                                float a = fabsf(v);
                                float c, fs, ws, b;
                                if (dir >= 0.0f)
                                {
                                    c = motor->friction_ff.c_pos;
                                    fs = motor->friction_ff.fs_pos;
                                    ws = motor->friction_ff.ws_pos;
                                    b = motor->friction_ff.b_pos;
                                }
                                else
                                {
                                    c = motor->friction_ff.c_neg;
                                    fs = motor->friction_ff.fs_neg;
                                    ws = motor->friction_ff.ws_neg;
                                    b = motor->friction_ff.b_neg;
                                }
                                if (ws < 1.0e-3f)
                                    ws = 1.0e-3f;
                                ff = c + (fs - c) * expf(-a / ws) + b * a;
                                ff *= friction_ff_gain(a);
                                if (dir < 0.0f)
                                    ff = -ff;
                            }
                            motor->speed_loop_hold = pid_out + ff;
                        }
                    }
                    pid_ref = motor->speed_loop_hold;
                }

                if (motor_setting->feedforward_flag & CURRENT_FEEDFORWARD)
                    pid_ref += *motor_controller->current_feedforward_ptr;

                if (motor->motor_type == M3508)
                {
                    /* 电流环已改为力矩环: 参考值和反馈值均为输出轴 N·m,
                     * PID 输出仍为 N·m, 最后统一换算成 C620 电流指令。 */
                    if (motor_setting->close_loop_type & CURRENT_LOOP)
                    {
                        float torque_meas = DJIMotorCurrentCommandToOutputTorqueNm(motor, (float)measure->real_current);
                        pid_ref = PIDCalculate(&motor_controller->current_PID, torque_meas, pid_ref);
                    }

                    if (motor_setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
                        pid_ref *= -1;

                    LIMIT_MIN_MAX(pid_ref, -DJIMotorMaxTorqueNm(motor), DJIMotorMaxTorqueNm(motor));
                    pid_ref = DJIMotorOutputTorqueToCurrentCommand(motor, pid_ref);
                    LIMIT_MIN_MAX(pid_ref, -DJI_M3508_CURRENT_CMD_MAX, DJI_M3508_CURRENT_CMD_MAX);
                }
                else
                {
                    // 其它 DJI 电机维持原有电流环
                    if (motor_setting->close_loop_type & CURRENT_LOOP)
                        pid_ref = PIDCalculate(&motor_controller->current_PID, (float)measure->real_current, pid_ref);

                    if (motor_setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
                        pid_ref *= -1;
                }

                set = (int16_t)pid_ref;
            }
        }

        // 分组填入发送数据
        group = motor->sender_group;
        num = motor->message_num;
        sender_assignment[group].tx_buff[2 * num] = (uint8_t)((uint16_t)set >> 8);         // 高八位
        sender_assignment[group].tx_buff[2 * num + 1] = (uint8_t)((uint16_t)set & 0x00ff); // 低八位
    }

    // 遍历flag,检查是否要发送这一帧报文
#ifdef FDCAN
    for (size_t i = 0; i < 9; ++i)
#else
    for (size_t i = 0; i < 6; ++i)
#endif
    {
        if (sender_enable_flag[i] && DJISenderGroupOnline((uint8_t)i))
        {
            CANTransmit(&sender_assignment[i], 1);
        }
    }
}
