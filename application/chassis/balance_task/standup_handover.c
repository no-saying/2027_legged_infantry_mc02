#include "standup_handover.h"
#include <math.h>
#include <string.h>

static int observation_valid(const StandupHandoverObservation *o)
{
    int i;
    if (!o || !isfinite(o->pitch) || !isfinite(o->pitch_rate) ||
        !isfinite(o->roll) || !isfinite(o->speed)) return 0;
    for (i = 0; i < 2; ++i)
        if (!isfinite(o->length[i]) || !isfinite(o->swing[i]) ||
            !isfinite(o->swing_rate[i])) return 0;
    return 1;
}

void StandupHandover_Reset(StandupHandover *h)
{
    if (h) memset(h, 0, sizeof(*h));
}

void StandupHandover_Observe(StandupHandover *h,
                            const StandupHandoverObservation *o,
                            float static_leg_load, float dt)
{
    int i, loaded = 1;
    if (!h || !o || !isfinite(dt) || dt <= 0.0f || dt > 0.01f) return;
    if (!o->support_valid || !isfinite(static_leg_load) || static_leg_load <= 0.0f)
        loaded = 0;
    for (i = 0; i < 2; ++i)
    {
        if (!o->support_valid || !isfinite(o->support[i]))
        {
            h->support_filtered[i] = 0.0f;
            loaded = 0;
            continue;
        }
        h->support_filtered[i] += dt / (0.020f + dt) *
                                  (o->support[i] - h->support_filtered[i]);
        if (!o->on_ground[i] || h->support_filtered[i] < 0.5f * static_leg_load)
            loaded = 0;
    }
    /* Both legs must carry load; one contact with several collision points is insufficient. */
    /* After takeover, allow normal load redistribution without chattering the
     * height ramp. Initial admission still requires the higher load threshold. */
    if (h->support_filtered[0] + h->support_filtered[1] <
        (h->started ? 1.3f : 1.6f) * static_leg_load)
        loaded = 0;
    h->loaded_time = loaded ? fminf(h->loaded_time + dt, 0.100f) : 0.0f;
    /* 交接还要求车体基本静止: 速度通道增益 ~19, 0.155 m/s 误差就会
     * 把轮矩顶满; 带速接管会直接跑飞。 */
    {
        int still = observation_valid(o) && fabsf(o->speed) < 0.10f;
        h->still_time = still ? fminf(h->still_time + dt, 0.100f) : 0.0f;
    }
}

uint8_t StandupHandover_Ready(const StandupHandover *h,
                             const StandupHandoverObservation *o)
{
    int i;
    if (!h || !observation_valid(o) || h->loaded_time < 0.020f ||
        (o->length[0] + o->length[1]) * 0.5f < STANDUP_HANDOVER_MIN_LEG_M ||
        fabsf(o->length[0] - o->length[1]) >= 0.040f ||
        fabsf(o->pitch) >= 0.45f || fabsf(o->pitch_rate) >= 2.0f ||
        fabsf(o->roll) >= 0.349066f) return 0U;
    for (i = 0; i < 2; ++i)
        if (o->length[i] < 0.176f || o->length[i] > 0.330f ||
            fabsf(o->swing[i]) >= 0.262f || fabsf(o->swing_rate[i]) >= 3.0f)
            return 0U;
    return 1U;
}

void StandupHandover_Start(StandupHandover *h,
                           const StandupHandoverObservation *o,
                           const float startup_input[4])
{
    int i;
    if (!h || !observation_valid(o) || !startup_input) return;
    h->elapsed = h->alpha = 0.0f;
    h->started = 1U;
    h->offset_valid = 0U;
    for (i = 0; i < 2; ++i)
    {
        h->height_ref[i] = o->length[i] * cosf(o->swing[i]);
        h->height_rate[i] = 0.0f;
    }
    memcpy(h->last_startup, startup_input, sizeof(h->last_startup));
}

void StandupHandover_Update(StandupHandover *h,
                            const StandupHandoverObservation *o, float dt)
{
    float t;
    int i, rise;
    if (!h || !h->started || !isfinite(dt) || dt <= 0.0f || dt > 0.01f) return;
    t = fminf(h->elapsed / STANDUP_HANDOVER_DURATION_S, 1.0f);
    /* Quintic smoothstep: zero slope and curvature at both ends. */
    h->alpha = t * t * t * (10.0f + t * (-15.0f + 6.0f * t));
    h->elapsed = fminf(h->elapsed + dt, STANDUP_HANDOVER_DURATION_S);
    rise = observation_valid(o) && h->loaded_time >= 0.020f;
    if (rise && (fabsf(o->pitch) >= 0.15f || fabsf(o->pitch_rate) >= 0.6f ||
                 fabsf(o->roll) >= 0.15f || fabsf(o->speed) >= 0.25f)) rise = 0;
    for (i = 0; i < 2; ++i)
        if (rise && (fabsf(o->swing[i]) >= 0.20f ||
                     fabsf(o->swing_rate[i]) >= 2.0f)) rise = 0;
    for (i = 0; i < 2; ++i)
    {
        float gap, v;
        if (!rise)
        {
            h->height_rate[i] = 0.0f;
            continue; /* Pause at the existing reference; never drop it onto the bench. */
        }
        gap = STANDUP_HANDOVER_HEIGHT_M - h->height_ref[i];
        /* Acceleration and braking limits give a smooth start and stop. */
        v = fminf(STANDUP_HANDOVER_RISE_MPS, sqrtf(2.0f * 0.15f * fabsf(gap)));
        if (gap < 0.0f) v = -v;
        h->height_rate[i] += fmaxf(-0.15f * dt,
                                   fminf(0.15f * dt, v - h->height_rate[i]));
        if (fabsf(h->height_rate[i] * dt) >= fabsf(gap))
        {
            h->height_ref[i] = STANDUP_HANDOVER_HEIGHT_M;
            h->height_rate[i] = 0.0f;
        }
        else h->height_ref[i] += h->height_rate[i] * dt;
    }
}

void StandupHandover_Blend(StandupHandover *h, float input[4])
{
    int i;
    if (!h || !h->started || !input) return;
    /* Retain LQR feedback throughout; smoothly remove the initial output mismatch. */
    for (i = 0; i < 4; ++i)
    {
        if (!h->offset_valid) h->offset[i] = h->last_startup[i] - input[i];
        input[i] += (1.0f - h->alpha) * h->offset[i];
    }
    h->offset_valid = 1U;
}
