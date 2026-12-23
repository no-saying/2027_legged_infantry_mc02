#include "chassis_def.h"
#include "standup_handover.h"
#include <math.h>
#include <string.h>

#ifndef LQR_WHEEL_TORQUE_MAX
#define LQR_WHEEL_TORQUE_MAX 3.0f
#endif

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
        if (!o->on_ground[i] || h->support_filtered[i] < 0.3f * static_leg_load)
            loaded = 0;
    }
    /* Both legs must carry load; one contact with several collision points is insufficient. */
    /* After takeover, allow normal load redistribution without chattering the
     * height ramp. Initial admission still requires the higher load threshold. */
    /* 地面恢复时轮子分担部分车重, 腿只承担 ~60-100N; 台架的 1.6x
     * 门限在地面永远达不到。降到 1.0x, 单腿 0.3x。 */
    if (h->support_filtered[0] + h->support_filtered[1] <
        (h->started ? 1.3f : 1.0f) * static_leg_load)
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
    float target, min_avg, min_leg;
    /* 不加静止门限: 2026-12-09 台架实测, 抬升到 0.176 m 时车体速度在
     * +0.2~0.5 m/s 来回晃 (phase1 轮子姿态环在保持平衡), |v|<0.10 持续
     * 100 ms 永远达不到, 交接一直不触发, 车爬到 0.186 m 还在晃, 最后只能
     * 手动断电、腿塌下. 速度交给 LQR 的限幅速度环处理, 这里不拦. */
    if (!h || !observation_valid(o)) return 0U;
    /* 短腿恢复与台架抬升使用各自目标。目标 190 mm 时仍为平均
     * 178 / 单腿 176 mm；短腿目标也保留 12 / 14 mm 跟踪余量。
     * 承重、姿态、摆速等准入不变，不能只降参考却仍卡在 176 mm。 */
    target = (isfinite(h->height_target) && h->height_target > 0.0f)
                 ? h->height_target : STANDUP_HANDOVER_HEIGHT_M;
    /* 地面恢复的交接目标 150mm: 允许 30mm 跟踪余量 (0.120), 腿摆到 0°
     * 且承重建立后立即交接, 不再等积分把腿从 0.13 顶到 0.138。
     * 台架 190mm 目标时仍是 min(0.178, target-0.030)=0.160。 */
    min_avg = fmaxf(0.092f, fminf(STANDUP_HANDOVER_MIN_LEG_M, target - 0.045f));
    min_leg = fmaxf(0.092f, min_avg - 0.002f);
    /* 机械下限: 摆角小 (±15°) 时允许到 92mm (实车 94 处压不下去),
     * 否则 115mm */
    min_leg = fmaxf(min_leg, 0.092f);
    if (h->loaded_time < 0.020f ||
        (o->length[0] + o->length[1]) * 0.5f < min_avg ||
        fabsf(o->length[0] - o->length[1]) >= 0.040f ||
        fabsf(o->pitch) >= 0.60f || fabsf(o->pitch_rate) >= 2.0f ||
        fabsf(o->roll) >= 0.349066f) return 0U;
    for (i = 0; i < 2; ++i)
    {
        float min_leg_i = (fabsf(o->swing[i]) <= 0.2617994f) ? 0.092f : 0.115f;
        if (min_leg_i < min_leg) min_leg_i = min_leg;
        if (o->length[i] < min_leg_i || o->length[i] > 0.330f ||
            fabsf(o->swing[i]) >= 0.4363323f || fabsf(o->swing_rate[i]) >= 3.0f)
            return 0U;
    }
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
    /* 抬升门放宽: 96mm 轮子磨车架, 必须尽快把腿长抬起来; 实车低速
     * 粘滑 v 可达 0.6~0.8、短腿段摆角会到 25°, 原 0.25/0.20 门会让
     * 抬升一直暂停. */
    if (rise && (fabsf(o->pitch) >= 0.30f || fabsf(o->pitch_rate) >= 2.0f ||
                 fabsf(o->roll) >= 0.20f || fabsf(o->speed) >= 0.60f)) rise = 0;
    for (i = 0; i < 2; ++i)
        if (rise && (fabsf(o->swing[i]) >= 0.45f ||
                     fabsf(o->swing_rate[i]) >= 3.0f)) rise = 0;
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

static float mismatch_weight(const StandupHandover *h, float duration)
{
    float t;
    if (!h || !h->started) return 0.0f;
    if (!isfinite(duration) || duration <= 0.0f) return 0.0f;
    t = fmaxf(0.0f, fminf(h->torque_elapsed / duration, 1.0f));
    return 1.0f - t * t * t * (10.0f + t * (-15.0f + 6.0f * t));
}

float StandupHandover_FeedbackAuthority(const StandupHandover *h)
{
    return 1.0f - mismatch_weight(h, STANDUP_HANDOVER_TORQUE_DURATION_S);
}


void StandupHandover_Clamp(const StandupHandover *h, float input[4])
{
    int i;
    if (!input) return;
    for (i = 0; i < 4; ++i)
    {
        float weight = mismatch_weight(h, i < 2 ?
            STANDUP_HANDOVER_WHEEL_TORQUE_DURATION_S :
            STANDUP_HANDOVER_TORQUE_DURATION_S);
        /* 稳态上限: 轮 LQR_WHEEL_TORQUE_MAX (3.0), 腿 12 N·m (给腿长环留关节余量)。
         * 首拍允许腿保留上一阶段执行器输出到 20 N·m, 再在 50 ms 内收回，
         * 保证腿部交接瞬间力矩连续。 */
        float steady = i < 2 ? LQR_WHEEL_TORQUE_MAX : 12.0f;
        float startup_max = i < 2 ? LQR_WHEEL_TORQUE_MAX : 20.0f;
        float limit = steady;
        if (h && h->started)
            limit += weight * fmaxf(0.0f, fminf(fabsf(h->last_startup[i]),
                                              startup_max) - limit);
        input[i] = fmaxf(-limit, fminf(limit, input[i]));
    }
}

void StandupHandover_Blend(StandupHandover *h, float input[4])
{
    int i;
    if (!h || !h->started || !input) return;
    /* 后续反馈变化直接通过。轮矩 10 ms 内接管以尽早制动，腿矩仍在
     * 50 ms 内过渡，避免为缩短滑行距离而加重腿部冲击。 */
    for (i = 0; i < 4; ++i)
    {
        float weight = mismatch_weight(h, i < 2 ?
            STANDUP_HANDOVER_WHEEL_TORQUE_DURATION_S :
            STANDUP_HANDOVER_TORQUE_DURATION_S);
        if (!h->offset_valid) h->offset[i] = h->last_startup[i] - input[i];
        /* 启动腿矩允许首拍保留到 20 N·m，过渡包络从合法启动值收回到 12。
         * 在差值叠加后限幅，保留饱和区内的反馈增量。 */
        input[i] += weight * h->offset[i];
    }
    h->offset_valid = 1U;
    StandupHandover_Clamp(h, input);
}
