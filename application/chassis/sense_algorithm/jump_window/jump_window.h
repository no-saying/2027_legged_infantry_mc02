/**
 * @file jump_window.h
 * @brief 测距/起跳窗口 (PDF 11.4), 200 Hz
 */
#ifndef CHASSIS_JUMP_WINDOW_H
#define CHASSIS_JUMP_WINDOW_H

#include "chassis_def.h"

typedef struct
{
    float timer;
    uint8_t initialized;
} JumpWindow_t;

void JumpWindow_Init(JumpWindow_t *jw);

/**
 * @param distance 前向距离 m
 * @param speed    前向速度 m/s
 * @param valid    测距有效
 * @param jump_switch 操作手/导航起跳开关
 */
void JumpWindow_Update(JumpWindow_t *jw, float distance, float speed,
                       uint8_t valid, uint8_t jump_switch, float dt,
                       ChassisDetect_t *detect);

#endif /* CHASSIS_JUMP_WINDOW_H */
