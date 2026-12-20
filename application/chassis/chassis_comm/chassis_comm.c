/**
 * @file chassis_comm.c
 * @brief 底盘命令/反馈通信入口 (从 chassis.c 拆出)
 */
#include "chassis_comm.h"
#include "work_mode.h"

#ifdef CHASSIS_BOARD
static void MergeChassisCommands(Chassis_t *c)
{
    uint32_t now = HAL_GetTick();

    /* 0x312 MOTION: vx/vy/wz + 安全/跳跃标志 */
    if (CANCommGet(c->can_comm[0], CAN_DATA_MIXED, &c->comm.motion))
    {
        c->comm.cmd.vx = -(float)c->comm.motion.vx_mmps * 0.001f;
        c->comm.cmd.vy = -(float)c->comm.motion.vy_mmps * 0.001f;
        c->comm.cmd.wz = (float)c->comm.motion.wz_mrads * 0.001f;
        c->comm.cmd.estop = (c->comm.motion.flags & CHASSIS_MOTION_ESTOP) ? 1U : 0U;
        c->comm.cmd.jump_request = (c->comm.motion.flags & CHASSIS_MOTION_JUMP_REQ) ? 1U : 0U;
        c->comm.cmd.jump_enable = (c->comm.motion.flags & CHASSIS_MOTION_JUMP_EN) ? 1U : 0U;
        /* 遥控 SD 一次性请求: 上升沿触发, 与云台板 100 ms 脉冲配合 */
        if ((c->comm.motion.flags & CHASSIS_MOTION_RECOVERY_REQ) &&
            !(c->comm.motion_flags_prev & CHASSIS_MOTION_RECOVERY_REQ))
            FsmCore_RequestRecovery(&c->fsm);
        if ((c->comm.motion.flags & CHASSIS_MOTION_STEP_REQ) &&
            !(c->comm.motion_flags_prev & CHASSIS_MOTION_STEP_REQ))
            FsmCore_RequestStep(&c->fsm);
        c->comm.motion_flags_prev = c->comm.motion.flags;
        c->comm.motion_last_ms = now;
    }
    /* 0x313 HEADING: 相对航向/工作模式/底盘模式 */
    if (CANCommGet(c->can_comm[1], CAN_DATA_MIXED, &c->comm.heading))
    {
        c->comm.cmd.offset_angle = (float)c->comm.heading.yaw_rel_cdeg * 0.01f * DEG2RAD;
        c->comm.cmd.work_mode = c->comm.heading.work_mode;
        chassis_work_mode.request = c->comm.heading.work_mode;
        c->comm.cmd.chassis_mode = c->comm.heading.chassis_mode;
        c->comm.supercap_enable =
            (c->comm.heading.flags & CHASSIS_HEADING_SUPERCAP) ? 1U : 0U;
        c->comm.switch_enable =
            (c->comm.heading.flags & CHASSIS_HEADING_LEG_SWITCH) ? 1U : 0U;
        if (c->comm.heading.flags & CHASSIS_HEADING_UI_INIT)
            MyUIInit();
        c->comm.gimbal_yaw_aligned =
            (c->comm.heading.flags & CHASSIS_HEADING_YAW_ALIGNED) ? 1U : 0U;
        c->comm.manual_leg_target_mm = c->comm.heading.leg_target_mm;
        c->comm.cmd_last_ms = now;
        c->comm.mode_rx_seen = 1U;
    }
    /* 0x314 AUX: 摩擦/窥视/弹速/功率/高度 */
    if (CANCommGet(c->can_comm[2], CAN_DATA_MIXED, &c->comm.aux))
    {
        c->comm.cmd.friction_mode = c->comm.aux.friction_mode;
        c->comm.peek_mode = c->comm.aux.peek_mode;
        c->comm.cmd.bullet_speed = c->comm.aux.bullet_speed;
        c->comm.cmd.chassis_power_limit = c->comm.aux.power_limit_w;
        c->comm.hang_height = (float)c->comm.aux.hang_height_mm * 0.001f;
    }

    /* 运动包超时 (100 ms): 速度指令归零 (模式包由 chassis.c 急停逻辑处理) */
    if ((uint32_t)(now - c->comm.motion_last_ms) > 100U)
    {
        c->comm.cmd.vx = 0.0f;
        c->comm.cmd.vy = 0.0f;
        c->comm.cmd.wz = 0.0f;
    }
}
#endif

void ChassisComm_Poll(Chassis_t *c)
{
    if (c == 0)
        return;
#ifdef CHASSIS_BOARD
    if (SubGetMessage(c->sub_cmd, &c->comm.cmd))
        c->comm.cmd_last_ms = HAL_GetTick();
    SubGetMessage(c->sub_power, &c->power_cmd);
    MergeChassisCommands(c);
#endif
}
