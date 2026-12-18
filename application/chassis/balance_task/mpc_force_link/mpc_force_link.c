/**
 * @file mpc_force_link.c
 * @brief MPC 力指令窗口监视与退化回退
 */
#include "mpc_force_link.h"
#include <math.h>
#include <string.h>

static MpcForceLink_t g_link;

static uint8_t force_in_range(float v)
{
    return (isfinite(v) && v >= MPC_FORCE_MIN_N && v <= MPC_FORCE_MAX_N) ? 1U : 0U;
}

void MpcForceLink_Init(void)
{
    memset(&g_link, 0, sizeof(g_link));
    g_link.active = 0U;
    g_link.fallback = 1U;
    g_link.initialized = 1U;
}

const MpcForceLink_t *MpcForceLink_GetState(void)
{
    if (!g_link.initialized)
        MpcForceLink_Init();
    return &g_link;
}

void MpcForceLink_OnRequest(uint32_t now_ms)
{
    if (!g_link.initialized)
        MpcForceLink_Init();
    g_link.last_request_ms = now_ms;
    g_link.request_pending = 1U;
    g_link.window_missed = 0U;
}

int MpcForceLink_OnForce(float force_left_n, float force_right_n,
                         uint16_t flags, uint8_t seq, uint32_t now_ms)
{
    if (!g_link.initialized)
        MpcForceLink_Init();

    if (!force_in_range(force_left_n) || !force_in_range(force_right_n) ||
        (flags & MPC_FORCE_FLAG_VALID) == 0U ||
        (flags & MPC_FORCE_FLAG_CONVERGED) == 0U ||
        (flags & MPC_FORCE_FLAG_FALLBACK) != 0U ||
        (flags & MPC_FORCE_FLAG_ESTOP) != 0U)
    {
        g_link.error_count++;
        return -1;
    }

    g_link.force[0] = force_left_n;
    g_link.force[1] = force_right_n;
    g_link.last_rx_ms = now_ms;
    g_link.seq = seq;
    g_link.last_flags = flags;
    g_link.have_valid = 1U;
    g_link.request_pending = 0U;
    g_link.window_missed = 0U;
    g_link.active = 1U;
    g_link.fallback = 0U;
    return 0;
}

void MpcForceLink_Update(uint32_t now_ms)
{
    uint8_t was_active;
    if (!g_link.initialized)
        MpcForceLink_Init();

    was_active = g_link.active;

    /* 本周期请求超过应答窗口仍无有效力：立即退化到腿长环。 */
    if (g_link.request_pending &&
        (uint32_t)(now_ms - g_link.last_request_ms) > MPC_FORCE_REPLY_WINDOW_MS)
    {
        g_link.request_pending = 0U;
        g_link.window_missed = 1U;
        g_link.have_valid = 0U;
        g_link.miss_count++;
    }

    /* 长时间没有新帧（例如没有 OnRequest 跟踪时）也退化。 */
    if (g_link.have_valid &&
        (uint32_t)(now_ms - g_link.last_rx_ms) > MPC_FORCE_LINK_TIMEOUT_MS)
    {
        g_link.have_valid = 0U;
        g_link.timeout_count++;
    }

    g_link.active = (g_link.have_valid && !g_link.window_missed) ? 1U : 0U;
    g_link.fallback = g_link.active ? 0U : 1U;
    if (was_active && !g_link.active)
        g_link.fallback_count++;
}

uint8_t MpcForceLink_IsActive(void)
{
    if (!g_link.initialized)
        MpcForceLink_Init();
    return g_link.active;
}

uint8_t MpcForceLink_GetForce(float out[2])
{
    if (!g_link.initialized)
        MpcForceLink_Init();
    if (!g_link.active || out == 0)
        return 0U;
    out[0] = g_link.force[0];
    out[1] = g_link.force[1];
    return 1U;
}
