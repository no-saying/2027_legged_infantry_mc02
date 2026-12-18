#ifndef CHASSIS_FEEDBACK_H
#define CHASSIS_FEEDBACK_H
#include "chassis_internal.h"
/* 1 kHz: 轮速峰峰值统计 (100 ms 窗口) */
void ChassisFeedback_WheelStats(Chassis_t *c, uint32_t tick);
/* 100 Hz: 超电/UI/反馈发布/USB 遥测 */
void ChassisFeedback_Publish(Chassis_t *c, uint32_t tick);
/* USB 遥测帧组装 (ChassisGetHostFeedback 的实现) */
void ChassisFeedback_GetHost(Chassis_t *c, Chassis_Host_Feedback_s *out);
#endif
