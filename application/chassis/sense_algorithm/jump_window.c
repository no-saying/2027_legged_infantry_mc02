/**
 * @file jump_window.c
 * @brief 速度相关起跳窗口
 */
#include "jump_window.h"
#include <math.h>

#define JUMP_DEBOUNCE 0.025f
#define JUMP_SPEED_MIN 1.0f

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void JumpWindow_Init(JumpWindow_t *jw)
{
    if (jw != 0)
        jw->timer = 0.0f, jw->initialized = 1U;
}

void JumpWindow_Update(JumpWindow_t *jw, float distance, float speed,
                       uint8_t valid, uint8_t jump_switch, float dt,
                       ChassisDetect_t *detect)
{
    float abs_speed, d_low, d_up, lower, upper;
    int in_window;

    if (jw == 0 || detect == 0)
        return;
    if (!jw->initialized)
        JumpWindow_Init(jw);
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.005f;

    abs_speed = fabsf(speed);
    d_low = 0.40f * abs_speed + 0.10f;
    d_up = 0.58f * abs_speed + 0.30f;
    lower = clampf(d_low, 0.50f, 1.92f);
    upper = clampf(d_up, 0.50f, 1.92f);

    in_window = valid && jump_switch &&
                abs_speed > JUMP_SPEED_MIN &&
                distance >= 0.30f && distance <= 1.75f &&
                distance >= lower && distance <= upper;

    if (in_window)
        jw->timer += dt;
    else
        jw->timer = 0.0f;

    detect->jump_allowed = (jw->timer >= JUMP_DEBOUNCE) ? 1U : 0U;
    if (detect->jump_allowed)
    {
        detect->need_jump = 1U;
        jw->timer = 0.0f;
    }
    else
    {
        detect->need_jump = 0U;
    }
}
