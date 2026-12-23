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
    float still_time; /* |speed|<0.10 m/s 持续时长 (仅统计, 不作交接判据) */
    float elapsed, alpha, torque_elapsed, height_ref[2], height_rate[2];
    float height_target; /* 默认 0.190 m，可由控制层设置工作高度 */
    float last_startup[4], offset[4]; /* wheel L/R, hip L/R */
    uint8_t started, offset_valid;
} StandupHandover;

#ifndef STANDUP_HANDOVER_DURATION_S
#define STANDUP_HANDOVER_DURATION_S 0.300f
#endif
/* 初始腿矩差值保持缓和消退，避免恢复关节冲击。 */
#ifndef STANDUP_HANDOVER_TORQUE_DURATION_S
#define STANDUP_HANDOVER_TORQUE_DURATION_S 0.050f
#endif
/* 轮矩直接负责接管后的纵向制动，单独缩短其初始差值消退时间。
 * 地面恢复路径使用 10 ms，台架路径保持和腿矩相同的 50 ms 过渡。 */
#ifndef STANDUP_HANDOVER_WHEEL_TORQUE_DURATION_S
#if defined(CHASSIS_RECOVERY_FALL_SEQ) && (CHASSIS_RECOVERY_FALL_SEQ == 0)
#define STANDUP_HANDOVER_WHEEL_TORQUE_DURATION_S STANDUP_HANDOVER_TORQUE_DURATION_S
#else
#define STANDUP_HANDOVER_WHEEL_TORQUE_DURATION_S 0.010f
#endif
#endif
#define STANDUP_HANDOVER_HEIGHT_M   0.190f
/* 地面恢复回摆末段的短腿承重目标；台架抬升仍用上面的 190 mm。 */
#ifndef RECOVERY_HANDOVER_LENGTH_M
#define RECOVERY_HANDOVER_LENGTH_M 0.120f
#endif
#ifndef STANDUP_HANDOVER_RISE_MPS
#define STANDUP_HANDOVER_RISE_MPS   0.030f
#endif
#define STANDUP_HANDOVER_MIN_LEG_M  0.178f

void StandupHandover_Reset(StandupHandover *h);
void StandupHandover_SetHeightTarget(StandupHandover *h, float height);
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
/* input 为限幅前的四路 LQR 输出；函数消退初始差值后执行输出限幅。 */
void StandupHandover_Blend(StandupHandover *h, float input[4]);
/* 附加修正从首拍 0 权限平滑接入；最终总输出使用同一交接包络。 */
float StandupHandover_FeedbackAuthority(const StandupHandover *h);
void StandupHandover_Clamp(const StandupHandover *h, float input[4]);

#endif
