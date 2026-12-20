/**
 * @file gimbal_debug.c
 * @brief 云台 USB 调试/直接力矩辨识命令状态与安全超时
 */
#include "gimbal_debug.h"
#include "main.h"
#include <math.h>

static volatile uint8_t s_regdump_req;
static uint8_t s_regdump_ready;
static float s_regdump_vals[6];

static struct
{
    uint8_t active;
    uint32_t last_ms;
    uint32_t timeout_ms;
    float yaw_nm;
    float pitch_nm;
    uint8_t origin_valid;
    float origin_yaw_deg;
} s_dbg;

static float clamp_sym(float v, float limit)
{
    if (!isfinite(v))
        return 0.0f;
    if (v > limit)
        return limit;
    if (v < -limit)
        return -limit;
    return v;
}

void GimbalDebug_Init(void)
{
    s_dbg.active = 0U;
    s_dbg.last_ms = 0U;
    s_dbg.timeout_ms = GIMBAL_DEBUG_TIMEOUT_DEFAULT_MS;
    s_dbg.yaw_nm = 0.0f;
    s_dbg.pitch_nm = 0.0f;
    s_dbg.origin_valid = 0U;
    s_dbg.origin_yaw_deg = 0.0f;
}

void GimbalDebug_Stop(void)
{
    s_dbg.active = 0U;
    s_dbg.yaw_nm = 0.0f;
    s_dbg.pitch_nm = 0.0f;
    s_dbg.origin_valid = 0U;
    s_dbg.origin_yaw_deg = 0.0f;
}

void GimbalDebug_TripLimit(void)
{
    s_dbg.active = 0U;
    s_dbg.yaw_nm = 0.0f;
    s_dbg.pitch_nm = 0.0f;
    /* 保留 origin_valid: 软限位触发后必须 GS 清零, 防止反复 GT 继续往外顶 */
}

void GimbalDebug_SetYawOrigin(float yaw_deg)
{
    if (!s_dbg.origin_valid && isfinite(yaw_deg))
    {
        s_dbg.origin_yaw_deg = yaw_deg;
        s_dbg.origin_valid = 1U;
    }
}

uint8_t GimbalDebug_GetYawOrigin(float *yaw_deg)
{
    if (!s_dbg.origin_valid)
        return 0U;
    if (yaw_deg != 0)
        *yaw_deg = s_dbg.origin_yaw_deg;
    return 1U;
}

void GimbalDebug_CommandTorque(float yaw_nm, float pitch_nm, uint32_t timeout_ms)
{
    if (timeout_ms == 0U)
        timeout_ms = GIMBAL_DEBUG_TIMEOUT_DEFAULT_MS;
    if (timeout_ms > GIMBAL_DEBUG_TIMEOUT_MAX_MS)
        timeout_ms = GIMBAL_DEBUG_TIMEOUT_MAX_MS;

    s_dbg.yaw_nm = clamp_sym(yaw_nm, GIMBAL_DEBUG_TORQUE_LIMIT_NM);
    s_dbg.pitch_nm = clamp_sym(pitch_nm, GIMBAL_DEBUG_TORQUE_LIMIT_NM);
    s_dbg.timeout_ms = timeout_ms;
    s_dbg.last_ms = HAL_GetTick();
    /* 全零命令也保持 OPEN_LOOP 使能(零力矩), 便于辨识前预热电机反馈;
     * 真正停止用 GS / E,1 / 超时. */
    s_dbg.active = 1U;
}

uint8_t GimbalDebug_IsTorqueActive(void)
{
    if (!s_dbg.active)
        return 0U;
    if ((uint32_t)(HAL_GetTick() - s_dbg.last_ms) > s_dbg.timeout_ms)
    {
        s_dbg.active = 0U;
        s_dbg.yaw_nm = 0.0f;
        s_dbg.pitch_nm = 0.0f;
        s_dbg.origin_valid = 0U; /* 超时结束本次辨识, 下次重新取原点 */
        return 0U;
    }
    return 1U;
}

uint8_t GimbalDebug_GetTorque(float *yaw_nm, float *pitch_nm)
{
    if (!GimbalDebug_IsTorqueActive())
    {
        if (yaw_nm != 0)
            *yaw_nm = 0.0f;
        if (pitch_nm != 0)
            *pitch_nm = 0.0f;
        return 0U;
    }
    if (yaw_nm != 0)
        *yaw_nm = s_dbg.yaw_nm;
    if (pitch_nm != 0)
        *pitch_nm = s_dbg.pitch_nm;
    return 1U;
}

void GimbalDebug_Task(void)
{
    (void)GimbalDebug_IsTorqueActive();
}

void GimbalDebug_RequestRegisterDump(void)
{
    s_regdump_req = 1U;
}

uint8_t GimbalDebug_TakeRegisterDumpRequest(void)
{
    if (!s_regdump_req)
        return 0U;
    s_regdump_req = 0U;
    s_regdump_ready = 0U;
    return 1U;
}

void GimbalDebug_SetRegisterDump(const float vals[6])
{
    if (vals == 0)
        return;
    for (uint8_t i = 0; i < 6U; i++)
        s_regdump_vals[i] = vals[i];
    s_regdump_ready = 1U;
}

uint8_t GimbalDebug_TakeRegisterDump(float out[6])
{
    if (!s_regdump_ready)
        return 0U;
    if (out != 0)
    {
        for (uint8_t i = 0; i < 6U; i++)
            out[i] = s_regdump_vals[i];
    }
    s_regdump_ready = 0U;
    return 1U;
}
