/**
 * @file gimbal_feedback.h
 * @brief 云台反馈发布 (同底盘 chassis_feedback): 发布 gimbal_feed
 */
#ifndef GIMBAL_FEEDBACK_H
#define GIMBAL_FEEDBACK_H

#include "gimbal_internal.h"

void GimbalFeedback_Init(void);

/**
 * @brief 推送云台状态到 gimbal_feed 话题
 */
void GimbalFeedback_Publish(GimbalContext *ctx);

#endif /* GIMBAL_FEEDBACK_H */
