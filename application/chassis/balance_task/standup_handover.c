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
    if (h) {
        memset(h, 0, sizeof(*h));
        h->height_target = STANDUP_HANDOVER_HEIGHT_M;
    }
}

void StandupHandover_SetHeightTarget(StandupHandover *h, float height)
{
    if (!h || !isfinite(height)) return;
    h->height_target = fmaxf(0.100f, fminf(0.330f, height));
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
    /* 统计连续低速时长；交接准入和速度误差门控由各自判据决定。 */
    {
        int still = observation_valid(o) && fabsf(o->speed) < 0.10f;
        h->still_time = still ? fminf(h->still_time + dt, 1.0f) : 0.0f;
    }
}

uint8_t StandupHandover_Ready(const StandupHandover *h,
                             const StandupHandoverObservation *o)
{
    int i;
    /* 不加静止门限: 2026-12-09 台架实测, 抬升到 0.176 m 时车体速度在
     * +0.2~0.5 m/s 来回晃 (phase1 轮子姿态环在保持平衡), |v|<0.10 持续
     * 100 ms 永远达不到, 交接一直不触发, 车爬到 0.186 m 还在晃, 最后只能
     * 手动断电、腿塌下. 速度交给 LQR 的限幅速度环处理, 这里不拦. */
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
    h->elapsed = h->alpha = h->torque_elapsed = 0.0f;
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
    /* 差值从首次 Blend 开始计时，避免首拍前的 Update 缩短力矩交接。 */
    if (h->offset_valid)
        h->torque_elapsed = fminf(h->torque_elapsed + dt,
                                  STANDUP_HANDOVER_TORQUE_DURATION_S);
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
        float target = h->height_target > 0.0f ? h->height_target : STANDUP_HANDOVER_HEIGHT_M;
        gap = target - h->height_ref[i];
        /* Acceleration and braking limits give a smooth start and stop. */
        v = fminf(STANDUP_HANDOVER_RISE_MPS, sqrtf(2.0f * 0.15f * fabsf(gap)));
        if (gap < 0.0f) v = -v;
        h->height_rate[i] += fmaxf(-0.15f * dt,
                                   fminf(0.15f * dt, v - h->height_rate[i]));
        if (fabsf(h->height_rate[i] * dt) >= fabsf(gap))
        {
            h->height_ref[i] = target;
            h->height_rate[i] = 0.0f;
        }
        else h->height_ref[i] += h->height_rate[i] * dt;
    }
}

static float mismatch_weight(const StandupHandover *h)
{
    float t;
    if (!h || !h->started) return 0.0f;
    t = fmaxf(0.0f, fminf(h->torque_elapsed /
                           STANDUP_HANDOVER_TORQUE_DURATION_S, 1.0f));
    return 1.0f - t * t * t * (10.0f + t * (-15.0f + 6.0f * t));
}

float StandupHandover_FeedbackAuthority(const StandupHandover *h)
{
    return 1.0f - mismatch_weight(h);
}

void StandupHandover_Clamp(const StandupHandover *h, float input[4])
{
    float weight = mismatch_weight(h);
    int i;
    if (!input) return;
    for (i = 0; i < 4; ++i)
    {
        float limit = i < 2 ? 3.0f : 12.0f;
        if (h && h->started)
            limit += weight * fmaxf(0.0f, fminf(fabsf(h->last_startup[i]),
                                              i < 2 ? 3.0f : 20.0f) - limit);
        input[i] = fmaxf(-limit, fminf(limit, input[i]));
    }
}

void StandupHandover_Blend(StandupHandover *h, float input[4])
{
    float weight;
    int i;
    if (!h || !h->started || !input) return;
    /* 仅消退初始输出差值，后续反馈变化直接通过。首拍连续，50 ms 内撤完，
     * 避免 300 ms 的高度交接把启动腿矩持续带入平衡。 */
    weight = mismatch_weight(h);
    for (i = 0; i < 4; ++i)
    {
        if (!h->offset_valid) h->offset[i] = h->last_startup[i] - input[i];
        /* 启动腿矩允许达到 20 N·m，过渡包络从合法启动值收回到 12。
         * 在差值叠加后限幅，保留饱和区内的反馈增量。 */
        input[i] += weight * h->offset[i];
    }
    h->offset_valid = 1U;
    StandupHandover_Clamp(h, input);
}
