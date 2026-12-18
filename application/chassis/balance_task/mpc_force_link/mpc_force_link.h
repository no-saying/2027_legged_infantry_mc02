/**
 * @file mpc_force_link.h
 * @brief RK3568 MPC 力指令接收窗口与退化回退管理
 *
 * 正常流程:
 *   1. STM32 发出 STATE 请求前/后调用 MpcForceLink_OnRequest(now_ms)；
 *   2. 收到合法 MPC_FORCE 帧后调用 MpcForceLink_OnForce(..., now_ms)；
 *   3. ChassisTask 每拍调用 MpcForceLink_Update(now_ms)。
 *
 * 退化规则:
 *   - 请求后超过 REPLY_WINDOW_MS 未收到有效力指令，本周期退化回当前腿长环；
 *   - 最近一次有效指令超过 LINK_TIMEOUT_MS 未刷新，链路判为超时并退化；
 *   - 非法数值/越界/valid 或 converged 标志不满足/请求回退/急停：拒收并计数；
 *   - MpcForceLink_IsActive() 只有在有效且新鲜时才为 1；否则使用现有腿长环。
 */
#ifndef CHASSIS_MPC_FORCE_LINK_H
#define CHASSIS_MPC_FORCE_LINK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef MPC_FORCE_REPLY_WINDOW_MS
#define MPC_FORCE_REPLY_WINDOW_MS 8U   /* 与 RS485 协议应答窗口一致 */
#endif
#ifndef MPC_FORCE_LINK_TIMEOUT_MS
#define MPC_FORCE_LINK_TIMEOUT_MS 30U  /* 连续 3 个 100Hz 周期无有效帧判超时 */
#endif
#ifndef MPC_FORCE_MIN_N
#define MPC_FORCE_MIN_N 0.0f
#endif
#ifndef MPC_FORCE_MAX_N
#define MPC_FORCE_MAX_N 400.0f
#endif

#define MPC_FORCE_FLAG_VALID       0x0001U
#define MPC_FORCE_FLAG_CONVERGED   0x0002U
#define MPC_FORCE_FLAG_SATURATED   0x0004U
#define MPC_FORCE_FLAG_FALLBACK    0x0008U
#define MPC_FORCE_FLAG_ESTOP       0x0010U

typedef struct
{
    float force[2];              /* 最新有效左右支撑力目标 N */
    uint32_t last_rx_ms;
    uint32_t last_request_ms;
    uint32_t seq;
    uint16_t last_flags;
    uint8_t have_valid;
    uint8_t request_pending;
    uint8_t window_missed;
    uint8_t active;
    uint8_t fallback;
    uint8_t initialized;
    uint32_t miss_count;         /* 应答窗口超时次数 */
    uint32_t timeout_count;      /* 链路刷新超时次数 */
    uint32_t error_count;        /* 非法帧/非法值次数 */
    uint32_t fallback_count;     /* 进入回退次数 */
} MpcForceLink_t;

void MpcForceLink_Init(void);
const MpcForceLink_t *MpcForceLink_GetState(void);

/* 发出 STATE 请求时调用（可选；不调用则仅按 LINK_TIMEOUT_MS 判超时）。 */
void MpcForceLink_OnRequest(uint32_t now_ms);

/**
 * 收到 MPC_FORCE 帧后调用。
 * flags 位定义与 RS485 协议一致：bit0 valid, bit1 converged, bit3 fallback, bit4 estop。
 * 返回 0 表示通过校验并更新，-1 表示被拒绝。
 */
int MpcForceLink_OnForce(float force_left_n, float force_right_n,
                         uint16_t flags, uint8_t seq, uint32_t now_ms);

/* 每拍调用：检查应答窗口和链路超时，更新 active/fallback。 */
void MpcForceLink_Update(uint32_t now_ms);

uint8_t MpcForceLink_IsActive(void);
uint8_t MpcForceLink_GetForce(float out[2]);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_MPC_FORCE_LINK_H */
