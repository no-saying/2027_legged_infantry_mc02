/**
 * @file chassis_feedback.c
 * @brief 反馈/UI/轮速统计/USB 遥测 (从 chassis.c 拆出)
 */
#include "chassis_feedback.h"

typedef struct
{
    float min[2];
    float max[2];
    float ripple[2];
} ChassisWheelStats;

static ChassisWheelStats wheel_stat = {
    {1.0e9f, 1.0e9f}, {-1.0e9f, -1.0e9f}, {0.0f, 0.0f}};

static void UpdateUIData(Chassis_t *c)
{
#ifdef CHASSIS_BOARD
    if (c->supercap)
    {
        c->ui_data.super_cap.buffer_energy =
            (float)c->supercap->CAN_SuperCapRXData.SuperCapEnergy;
        c->ui_data.super_cap.SuperCapReady =
            (c->supercap->CAN_SuperCapRXData.SuperCapReady == READY) ? 1 : 0;
    }
    c->ui_data.friction_mode = c->cmd_aux.friction_mode;
    c->ui_data.height = c->hang_height;
    c->ui_data.switch_flag =
        (c->cmd_heading.flags & CHASSIS_HEADING_LEG_SWITCH) ? 1U : 0U;
    c->ui_data.enable_super_cap =
        (c->cmd_heading.flags & CHASSIS_HEADING_SUPERCAP) ? 1U : 0U;
    c->ui_data.peek_mode = c->cmd_aux.peek_mode;
    c->ui_data.super_cap.chassis_power_mx = c->power_cmd.chassis_power_mx;
    c->ui_data.Chassis_Power_Data.chassis_power_mx = c->power_cmd.chassis_power_mx;
    c->ui_data.reverse_flag =
        (c->cmd_heading.flags & CHASSIS_HEADING_REVERSE) ? 1U : 0U;
    for (uint8_t i = 0; i < 4; i++)
        c->ui_data.leg_motor.motor[i] =
            c->leg_motors[i] ? c->leg_motors[i]->measure.T_Mos : 0.0f;
#endif
}

void ChassisFeedback_WheelStats(Chassis_t *c, uint32_t tick)
{
    int wi;
    if (c == 0)
        return;
    for (wi = 0; wi < CHASSIS_WHEEL_NUM; wi++)
    {
        if (c->wheel_motors[wi] != NULL)
        {
            float ratio = DJIMotorOutputReductionRatio(c->wheel_motors[wi]);
            float spd = c->wheel_motors[wi]->measure.speed_aps *
                        0.017453292519943295f / (ratio > 1.0e-3f ? ratio : 1.0f);
            if (spd < wheel_stat.min[wi]) wheel_stat.min[wi] = spd;
            if (spd > wheel_stat.max[wi]) wheel_stat.max[wi] = spd;
        }
    }
    if ((tick % 100U) == 0U)
    {
        for (wi = 0; wi < CHASSIS_WHEEL_NUM; wi++)
        {
            wheel_stat.ripple[wi] =
                (wheel_stat.min[wi] < 1.0e8f && wheel_stat.max[wi] > -1.0e8f)
                    ? (wheel_stat.max[wi] - wheel_stat.min[wi]) : 0.0f;
            wheel_stat.min[wi] = 1.0e9f;
            wheel_stat.max[wi] = -1.0e9f;
        }
    }
}

void ChassisFeedback_Publish(Chassis_t *c, uint32_t tick)
{
    if (c == 0 || (tick % 10U) != 0U)
        return;

    if (c->supercap)
    {
        uint16_t target = 45;
        if (c->referee)
            target = (uint16_t)c->referee->GameRobotState.chassis_power_limit;
        c->supercap->TX_Temp.power_target_w = target;
        /* 超电不在线时不要发 0x2C8: 没人 ACK 会把 CAN3 打进 bus-off,
         * 反过来连累同总线的 DM-IMU */
        if (get_supercap_online_state())
            SuperCapSend(c->supercap);
    }
    for (uint8_t i = 0; i < HUBS_NUMBER; i++)
    {
        if (c->wheel_motors[i])
        {
            c->feedback.motor_speed[i] =
                c->wheel_motors[i]->measure.speed_aps / 6.0f;
            c->feedback.motor_current[i] =
                c->wheel_motors[i]->measure.real_current;
        }
    }
    c->feedback.real_wz = c->ctx.state.phi_dot;
    c->feedback.chassis_power_limit = 90;
#ifdef CHASSIS_BOARD
    if (c->pub)
        PubPushMessage(c->pub, (void *)&c->feedback);
#endif
    UpdateUIData(c);
#if CHASSIS_DEBUG_ENABLE
    ChassisDebugUsb_Send();
#endif
#ifdef CHASSIS_BOARD
    /* 底盘 -> 云台板反馈 (0x311/0x315/0x316, 100 Hz) */
    {
        Chassis_Fb_State_s st;
        Chassis_Fb_Leg_s fl;
        Chassis_Fb_Status_s fs;
        float vx_mm = c->ctx.state.s_dot * 1000.0f;
        float wz_mr = c->ctx.state.phi_dot * 1000.0f;

        if (vx_mm > 32767.0f) vx_mm = 32767.0f;
        if (vx_mm < -32768.0f) vx_mm = -32768.0f;
        if (wz_mr > 32767.0f) wz_mr = 32767.0f;
        if (wz_mr < -32768.0f) wz_mr = -32768.0f;
        st.vx_mmps = (int16_t)vx_mm;
        st.wz_mrads = (int16_t)wz_mr;
        st.pitch_cdeg = (int16_t)(c->raw.imu.pitch * 5729.57795f);
        st.roll_cdeg = (int16_t)(c->raw.imu.roll * 5729.57795f);

        fl.len_l_mm = (uint16_t)(c->estimator.joints.leg[0].length * 1000.0f + 0.5f);
        fl.len_r_mm = (uint16_t)(c->estimator.joints.leg[1].length * 1000.0f + 0.5f);
        fl.support_l_n = (int16_t)c->estimator.support.force[0];
        fl.support_r_n = (int16_t)c->estimator.support.force[1];

        fs.power_w = c->feedback.chassis_power;
        fs.limit_w = c->cmd.chassis_power_limit;
        fs.mode = (uint8_t)c->ctx.mode;
        fs.fault = (uint8_t)c->detect.fault;
        fs.flags = (uint8_t)((chassis_balance_arm ? CHASSIS_STATUS_ARMED : 0U) |
                             ((c->detect.on_ground[0] ? CHASSIS_STATUS_GROUND_L : 0U)) |
                             ((c->detect.on_ground[1] ? CHASSIS_STATUS_GROUND_R : 0U)) |
                             ((c->estimator.valid ? CHASSIS_STATUS_VALID : 0U)) |
                             ((c->control_ready ? CHASSIS_STATUS_READY : 0U)) |
                             ((c->fsm.recovery.completed ? CHASSIS_STATUS_HANDOVER : 0U)));
        fs.supercap_pct = (uint8_t)(c->raw.supercap_energy_pct + 0.5f);

        if (c->can_comm[0]) CANCommSend(c->can_comm[0], &st, CAN_DATA_MIXED);
        if (c->can_comm[1]) CANCommSend(c->can_comm[1], &fl, CAN_DATA_MIXED);
        if (c->can_comm[2]) CANCommSend(c->can_comm[2], &fs, CAN_DATA_MIXED);
    }
#endif
}

void ChassisFeedback_GetHost(Chassis_t *c, Chassis_Host_Feedback_s *out)
{
    int i;

    if (c == 0 || out == 0)
        return;
    memset(out, 0, sizeof(*out));
    out->now_ms = (uint32_t)DWT_GetTimeline_ms();
    out->mode = (uint8_t)c->ctx.mode;
    out->valid = c->estimator.valid;
    out->fault = (uint8_t)c->detect.fault;
    out->s = c->ctx.state.s;
    out->s_dot = c->ctx.state.s_dot;
    out->phi = c->ctx.state.phi;
    out->phi_dot = c->ctx.state.phi_dot;
    /* 显示用 IMU 原始约定(低头为正), 控制状态内部是反向的 */
    out->pitch = c->raw.imu.pitch;
    out->pitch_dot = c->raw.imu.gyro[1];
    out->roll = c->raw.imu.roll;
    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        out->leg_len[i] = c->estimator.joints.leg[i].length;
        out->leg_swing[i] = c->estimator.joints.leg[i].swing;
        out->leg_len_dot[i] = c->estimator.joints.leg[i].length_dot;
        out->leg_swing_dot[i] = c->estimator.joints.leg[i].swing_dot;
        out->support[i] = c->estimator.support.force[i];
        out->wheel_torque[i] = c->virtual_input.wheel_torque[i];
    }
    out->trust = c->estimator.trust;
    out->ltr = c->estimator.support.ltr;
    out->wheel_speed[0] = c->estimator.odom.left;
    out->wheel_speed[1] = c->estimator.odom.right;
    for (i = 0; i < CHASSIS_WHEEL_NUM; i++)
    {
        if (c->wheel_motors[i] != NULL)
        {
            out->wheel_raw_speed[i] =
                c->wheel_motors[i]->measure.speed_aps *
                (0.017453292519943295f / DJI_M3508_NEW_RATIO);
        }
        out->wheel_ripple[i] = wheel_stat.ripple[i];
    }
    out->lqr_u[0] = c->virtual_input.wheel_torque[0];
    out->lqr_u[1] = c->virtual_input.wheel_torque[1];
    out->lqr_u[2] = c->virtual_input.leg_torque[0];
    out->lqr_u[3] = c->virtual_input.leg_torque[1];
}
