/**
 * @file chassis_power_control.c
 * @brief 兼容入口：文档第 12 章功率限制的 UI/消息发布
 *
 * 旧的“按电机电流/速度反解电流上下限 + PID 分配功率”已废弃：
 * 功率限制改为在 ChassisTask 速度指令层由 power/power_limit.c 输出降额
 * 系数 lambda；本文件只把最近一次预测功率发布给 UI/反馈，避免继续把
 * 错误的电流反解结果带入反馈链路。
 */
#include "chassis_power_control.h"
#include "message_center.h"
#include "robot_def.h"
#include "chassis_def.h"
#include "power_limit.h"
#include <string.h>

static Publisher_t *chassis_power_pub;
static Chassis_Power_Data_s chassis_power_send;

void chassis_power_control_init(void)
{
    PowerLimit_Init();
    memset(&chassis_power_send, 0, sizeof(chassis_power_send));
    chassis_power_pub = PubRegister("power_cmd", sizeof(Chassis_Power_Data_s));
}

void chassis_power_control(void)
{
    memset(&chassis_power_send, 0, sizeof(chassis_power_send));
#if CHASSIS_POWER_LIMIT_ENABLE
    PowerLimitOutput_t out;
    PowerLimit_GetLast(&out);
    /* UI 只读取 chassis_power_mx 显示；这里给功率模型预测值。 */
    chassis_power_send.chassis_power_mx = out.p_pred;
#endif
    if (chassis_power_pub != 0)
        PubPushMessage(chassis_power_pub, (void *)&chassis_power_send);
}
