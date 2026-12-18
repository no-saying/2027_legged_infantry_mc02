/**
 * @file chassis_debug_usb.c
 * @brief 底盘侧 USB 上位机 (调试) 命令实现 (2026-12-10 从 chassis.c 拆出)
 */
#include "chassis_debug_usb.h"

#if CHASSIS_DEBUG_ENABLE

#include "robot_def.h" /* CHASSIS_BOARD / GIMBAL_BOARD 板型选择 */
#include "master_process.h"

/* VisionInit 返回的接收数据 (master_machine 内部静态实例) */
static Vision_Recv_s *host_cmd;

void ChassisDebugUsb_Init(void)
{
#ifdef CHASSIS_BOARD
    host_cmd = VisionInit(NULL, NULL); /* USB VCP 调试/控制 */
#else
    /* 云台板: 视觉串口由 robot_cmd 初始化, 底盘侧不重复初始化 */
    host_cmd = 0;
#endif
}

void ChassisDebugUsb_Poll(void)
{
#ifdef CHASSIS_BOARD
    VisionProcess();
#endif
}

uint8_t ChassisDebugUsb_Estop(void)
{
    return (host_cmd != 0 && host_cmd->estop) ? 1U : 0U;
}

void ChassisDebugUsb_ApplyCommand(ChassisCtx_t *ctx)
{
    if (ctx == 0 || host_cmd == 0)
        return;
    ctx->command.speed = host_cmd->v;
    ctx->command.yaw_rate = host_cmd->w;
}

void ChassisDebugUsb_Send(void)
{
#ifdef CHASSIS_BOARD
    VisionSend();
#endif
}

#endif /* CHASSIS_DEBUG_ENABLE */
