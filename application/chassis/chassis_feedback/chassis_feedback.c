/**
 * @file chassis_feedback.c
 * @brief 反馈/UI/轮速统计/USB 遥测 (从 chassis.c 拆出)
 */
#include "chassis_feedback.h"
#include "joint_calibration.h"
#include "output_map.h"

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
    c->ui_data.friction_mode = c->comm.aux.friction_mode;
    c->ui_data.height = c->comm.hang_height;
    c->ui_data.switch_flag =
        (c->comm.heading.flags & CHASSIS_HEADING_LEG_SWITCH) ? 1U : 0U;
    c->ui_data.enable_super_cap =
        (c->comm.heading.flags & CHASSIS_HEADING_SUPERCAP) ? 1U : 0U;
    c->ui_data.peek_mode = c->comm.aux.peek_mode;
    c->ui_data.super_cap.chassis_power_mx = c->power_cmd.chassis_power_mx;
    c->ui_data.Chassis_Power_Data.chassis_power_mx = c->power_cmd.chassis_power_mx;
    c->ui_data.reverse_flag =
        (c->comm.heading.flags & CHASSIS_HEADING_REVERSE) ? 1U : 0U;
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
        /* 机体俯仰角速度 (抬头为正): state.theta_b_dot 与模型 θ_b 同号=抬头为正,
         * 见 chassis_estimator.c. 供云台 pitch 速度前馈补偿基座振荡. */
        st.pitch_rate_mrads = (int16_t)(c->ctx.state.theta_b_dot * 1000.0f);

        fl.len_l_mm = (uint16_t)(c->estimator.joints.leg[0].length * 1000.0f + 0.5f);
        fl.len_r_mm = (uint16_t)(c->estimator.joints.leg[1].length * 1000.0f + 0.5f);
        fl.support_l_n = (int16_t)c->estimator.support.force[0];
        fl.support_r_n = (int16_t)c->estimator.support.force[1];

        fs.power_w = c->feedback.chassis_power;
        fs.limit_w = c->comm.cmd.chassis_power_limit;
        fs.mode = (uint8_t)c->ctx.mode;
        fs.fault = (uint8_t)c->detect.fault;
        fs.flags = (uint8_t)((chassis_balance_arm ? CHASSIS_STATUS_ARMED : 0U) |
                             ((c->detect.on_ground[0] ? CHASSIS_STATUS_GROUND_L : 0U)) |
                             ((c->detect.on_ground[1] ? CHASSIS_STATUS_GROUND_R : 0U)) |
                             ((c->estimator.valid ? CHASSIS_STATUS_VALID : 0U)) |
                             ((c->control_ready ? CHASSIS_STATUS_READY : 0U)) |
                             ((c->fsm.recovery.completed ? CHASSIS_STATUS_HANDOVER : 0U)) |
                             (((c->fsm.recovery.phase == FSM_RECOVERY_FALL_YAW_FRONT)
                                   ? CHASSIS_STATUS_YAW_ALIGN_REQ : 0U)));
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
    /* RECOVERY 的虚拟输入写在 ctx.input (fsm_recovery), 其余模式写
     * virtual_input; 遥测跟随当前实际下发源, 否则恢复期间看到的是旧值。 */
    const ChassisVirtualInput_t *u;

    if (c == 0 || out == 0)
        return;
    memset(out, 0, sizeof(*out));
    u = (c->ctx.mode == CHASSIS_MODE_RECOVERY) ? &c->ctx.input : &c->virtual_input;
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
        out->wheel_torque[i] = u->wheel_torque[i];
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
    out->lqr_u[0] = u->wheel_torque[0];
    out->lqr_u[1] = u->wheel_torque[1];
    out->lqr_u[2] = u->leg_torque[0];
    out->lqr_u[3] = u->leg_torque[1];

    /* 状态机/健康诊断: 区分"电源层不健康"与"仲裁层强制急停" */
    out->fsm_estop = c->fsm.estop;
    out->fsm_abnormal = c->fsm.events.abnormal;
    out->hard_stop = ChassisHardStopActive();
    out->power_state = (uint8_t)c->fsm.power.state;
    out->power_ready = SensorSnapshot_PowerReady(&c->raw);
    out->imu_valid = c->raw.imu.valid;
    out->leg_online_mask = (uint8_t)((c->raw.leg_online[0] ? 1U : 0U) |
                                     (c->raw.leg_online[1] ? 2U : 0U) |
                                     (c->raw.leg_online[2] ? 4U : 0U) |
                                     (c->raw.leg_online[3] ? 8U : 0U));
    out->wheel_online_mask = (uint8_t)((c->raw.wheel_online[0] ? 1U : 0U) |
                                       (c->raw.wheel_online[1] ? 2U : 0U));
    out->mode_rx_seen = c->comm.mode_rx_seen;
    out->cmd_chassis_mode = (uint8_t)c->comm.cmd.chassis_mode;
    out->cmd_age_ms = (uint32_t)HAL_GetTick() - c->comm.cmd_last_ms;
    out->power_timer_ms = c->fsm.power.timer;
    out->recovery_phase = (uint8_t)c->fsm.recovery.phase;
    out->fall_stop_reason = c->fsm.recovery.fall_stop_reason;
    out->recovery_exit_bits = c->fsm.recovery.exit_bits;
    for (int j = 0; j < 2; ++j)
    {
        out->leg_dbg_force[j] = c->leg_ctrl.dbg_force[j];
        out->leg_dbg_pid[j] = c->leg_ctrl.dbg_pid[j];
        out->leg_dbg_ff[j] = c->leg_ctrl.dbg_ff[j];
        out->leg_dbg_brk[j] = c->leg_ctrl.dbg_brk[j];
        out->leg_dbg_assist[j] = c->leg_ctrl.dbg_assist[j];
        out->leg_dbg_damp[j] = c->leg_ctrl.dbg_damp[j];
    }
    {
        OutputMapDebug_t om;
        OutputMap_GetDebug(&om);
        for (int j = 0; j < 2; ++j)
        {
            out->leg_dbg_m_len[j] = om.m_len[j];
            out->leg_dbg_m_des[j] = om.m_des[j];
            out->leg_dbg_m_lim[j] = om.m_lim[j];
            out->leg_dbg_tau_front[j] = om.tau_front[j];
            out->leg_dbg_tau_rear[j] = om.tau_rear[j];
        }
    }
    out->chassis_dt_ms = ChassisLoopDtMs();
    out->chassis_loops = ChassisLoopCount();
    out->osc_period_us[0] = c->fsm.recovery.osc_period_us[0];
    out->osc_period_us[1] = c->fsm.recovery.osc_period_us[1];
    out->cyccnt = ChassisCyccntSnap();
    out->dwt_us = ChassisDwtUsSnap();
    out->body_us = ChassisBodyUs();
    out->tick_ms = ChassisTickSnap();
    /* 遥测 48~51: 直接上报 4 个腿部 DM 电机的实际力矩指令 (pid_ref,
     * 输出轴 N·m), ID 顺序。虚拟力路径下 recovery.joint_tau 恒为 0,
     * 看不到电机出力, 所以这里改读电机实例。 */
    for (int j = 0; j < 4; ++j)
    {
        out->joint_tau[j] = (c->leg_motors[j] != 0) ?
                            c->leg_motors[j]->pid_ref : 0.0f;
        out->motor_angle[j] = (c->leg_motors[j] != 0) ?
                              c->leg_motors[j]->measure.position : 0.0f;
        out->motor_torque[j] = (c->leg_motors[j] != 0) ?
                               c->leg_motors[j]->measure.torque : 0.0f;
    }
    out->com_mass = c->estimator.com.mass;
    out->com_x = c->estimator.com.x_com;
    out->com_y = c->estimator.com.y_com;
    out->com_pitch_trim = c->estimator.com.pitch_trim;
    out->com_swing_trim = c->estimator.com.swing_trim;
    out->com_confidence = c->estimator.com.confidence;
    out->com_valid = c->estimator.com.valid;
}
