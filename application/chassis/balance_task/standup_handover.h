#ifndef STANDUP_HANDOVER_H
#define STANDUP_HANDOVER_H

#include <stdint.h>

/* No hardware dependencies: the same handover runs in firmware and host simulation. */
typedef struct
{
    float length[2], swing[2], swing_rate[2], support[2];
    float pitch, pitch_rate, roll, speed;
    uint8_t support_valid, on_ground[2];
} StandupHandoverObservation;

typedef struct
{
    float support_filtered[2], loaded_time;
    float still_time; /* |speed|<0.10 m/s 持续时长, 交接要求 100 ms */
    float elapsed, alpha, height_ref[2], height_rate[2];
    float last_startup[4], offset[4]; /* wheel L/R, hip L/R */
    uint8_t started, offset_valid;
} StandupHandover;

#ifndef STANDUP_HANDOVER_DURATION_S
#define STANDUP_HANDOVER_DURATION_S 0.300f
#endif
#define STANDUP_HANDOVER_HEIGHT_M   0.190f
#ifndef STANDUP_HANDOVER_RISE_MPS
#define STANDUP_HANDOVER_RISE_MPS   0.030f
#endif
#define STANDUP_HANDOVER_MIN_LEG_M  0.178f

void StandupHandover_Reset(StandupHandover *h);
void StandupHandover_Observe(StandupHandover *h,
                            const StandupHandoverObservation *o,
                            float static_leg_load, float dt);
uint8_t StandupHandover_Ready(const StandupHandover *h,
                             const StandupHandoverObservation *o);
void StandupHandover_Start(StandupHandover *h,
                           const StandupHandoverObservation *o,
                           const float startup_input[4]);
void StandupHandover_Update(StandupHandover *h,
                            const StandupHandoverObservation *o, float dt);
void StandupHandover_Blend(StandupHandover *h, float input[4]);

#endif
