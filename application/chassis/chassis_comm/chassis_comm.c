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
    if (CANCommGet(c->can_comm[0], CAN_DATA_MIXED, &c->cmd_motion))
    {
        c->cmd.vx = -(float)c->cmd_motion.vx_mmps * 0.001f;
        c->cmd.vy = -(float)c->cmd_motion.vy_mmps * 0.001f;
        c->cmd.wz = (float)c->cmd_motion.wz_mrads * 0.001f;
        c->cmd.estop = (c->cmd_motion.flags & CHASSIS_MOTION_ESTOP) ? 1U : 0U;
        c->cmd.jump_request = (c->cmd_motion.flags & CHASSIS_MOTION_JUMP_REQ) ? 1U : 0U;
        c->cmd.jump_enable = (c->cmd_motion.flags & CHASSIS_MOTION_JUMP_EN) ? 1U : 0U;
        c->motion_last_ms = now;
    }
    /* 0x313 HEADING: 相对航向/工作模式/底盘模式 */
    if (CANCommGet(c->can_comm[1], CAN_DATA_MIXED, &c->cmd_heading))
    {
        c->cmd.offset_angle = (float)c->cmd_heading.yaw_rel_cdeg * 0.01f * DEG2RAD;
        c->cmd.work_mode = c->cmd_heading.work_mode;
        chassis_work_mode.request = (ChassisWorkMode_e)c->cmd_heading.work_mode;
        c->cmd.chassis_mode = (chassis_mode_e)c->cmd_heading.chassis_mode;
        c->leg_mode = (chassis_mode_leg)c->cmd_heading.leg_mode;
        c->supercap_enable =
            (c->cmd_heading.flags & CHASSIS_HEADING_SUPERCAP) ? 1U : 0U;
        c->switch_enable =
            (c->cmd_heading.flags & CHASSIS_HEADING_LEG_SWITCH) ? 1U : 0U;
        if (c->cmd_heading.flags & CHASSIS_HEADING_UI_INIT)
            MyUIInit();
        c->gimbal_yaw_aligned =
            (c->cmd_heading.flags & CHASSIS_HEADING_YAW_ALIGNED) ? 1U : 0U;
        c->cmd_last_ms = now;
        c->mode_rx_seen = 1U;
    }
    /* 0x314 AUX: 摩擦/窥视/弹速/功率/高度 */
    if (CANCommGet(c->can_comm[2], CAN_DATA_MIXED, &c->cmd_aux))
    {
        c->cmd.friction_mode = c->cmd_aux.friction_mode;
        c->peek_mode = (chassis_peek_mode)c->cmd_aux.peek_mode;
        c->cmd.bullet_speed = c->cmd_aux.bullet_speed;
        c->cmd.chassis_power_limit = c->cmd_aux.power_limit_w;
        c->hang_height = (float)c->cmd_aux.hang_height_mm * 0.001f;
    }

    /* 运动包超时 (100 ms): 速度指令归零 (模式包由 chassis.c 急停逻辑处理) */
    if ((uint32_t)(now - c->motion_last_ms) > 100U)
    {
        c->cmd.vx = 0.0f;
        c->cmd.vy = 0.0f;
        c->cmd.wz = 0.0f;
    }
}
#endif

void ChassisComm_Poll(Chassis_t *c)
{
    if (c == 0)
        return;
#ifdef CHASSIS_BOARD
    if (SubGetMessage(c->sub_cmd, &c->cmd))
        c->cmd_last_ms = HAL_GetTick();
    SubGetMessage(c->sub_power, &c->power_cmd);
    MergeChassisCommands(c);
#endif
}
