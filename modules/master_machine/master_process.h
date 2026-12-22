#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include <stdint.h>
#include "bsp_usart.h"
#include "bsp_usb.h"

#define VISION_RECV_SIZE 36u
#define VISION_SEND_SIZE 36u
#define Nav_RECV_SIZE 22u

#pragma pack(1)

typedef enum
{
    NO_FIRE = 0,
    AUTO_FIRE = 1,
    AUTO_AIM = 2
} Fire_Mode_e;

typedef enum
{
    NO_TARGET = 0,
    TARGET_CONVERGING = 1,
    READY_TO_FIRE = 2
} Target_State_e;

typedef enum
{
    NO_TARGET_NUM = 0,
    HERO1 = 1,
    ENGINEER2 = 2,
    INFANTRY3 = 3,
    INFANTRY4 = 4,
    INFANTRY5 = 5,
    OUTPOST = 6,
    SENTRY = 7,
    BASE = 8
} Target_Type_e;

typedef enum __attribute__((packed))
{
    BULLET_SPEED_NONE = 0,
    BIG_AMU_10 = 10,
    SMALL_AMU_15 = 15,
    BIG_AMU_16 = 16,
    SMALL_AMU_18 = 18,
    SMALL_AMU_30 = 30,
} Bullet_Speed_e;

typedef enum
{
    COLOR_NONE = 0,
    COLOR_BLUE = 1,
    COLOR_RED = 2,
} Enemy_Color_e;

typedef enum
{
    VISION_MODE_AIM = 0,
    VISION_MODE_SMALL_BUFF = 1,
    VISION_MODE_BIG_BUFF = 2
} Work_Mode_e;

/* USB 接收: 底盘板解析 vx,az; 云台板解析 yaw,pitch[,fire]
 * 云台板自瞄模式 (GIMBAL_BOARD 且未定义 GIMBAL_DEBUG_ENABLE) 解析 SP 二进制帧
 * VisionToGimbal (29B: 'S','P' + mode + 6*float + CRC16; 上位机单位为弧度),
 * 解析时换算为度制 (deg / deg/s / deg/s^2), 与 robot_cmd/gimbal 现有角度制一致；
 * 发送 GimbalToVision (43B: 'S','P' + mode + q[4] + yaw/pitch/... + CRC16). */
typedef struct
{
    Fire_Mode_e fire_mode;
    Target_State_e target_state;
    Target_Type_e target_type;
    float yaw;       /* deg */
    float pitch;     /* deg */
    float yaw_vel;   /* deg/s, 自瞄轨迹 yaw 角速度 */
    float yaw_acc;   /* deg/s^2, 自瞄轨迹 yaw 角加速度 */
    float pitch_vel; /* deg/s, 自瞄轨迹 pitch 角速度 */
    float pitch_acc; /* deg/s^2, 自瞄轨迹 pitch 角加速度 */
    uint8_t aim_mode;/* VisionToGimbal.mode: 0 不控制 / 1 控云台不开火 / 2 控云台且开火 */
    uint8_t vision_valid; /* 视觉控制目标有效 (250ms 内有新帧) */
    uint8_t fire_valid;   /* 视觉开火有效 (100ms 内有新帧) */
    uint8_t fire_tem;
    uint8_t estop;
    float v;
    float w;
} Vision_Recv_s;

typedef struct
{
    Fire_Mode_e fire_mode;
    Target_State_e target_state;
    Target_Type_e target_type;
    float yaw;
    float pitch;
    uint8_t shoot;
    float vx;
    float vy;
    float wz;
    float spin;
} Nav_Recv_s;

typedef struct
{
    Enemy_Color_e enemy_color;
    Work_Mode_e work_mode;
    Bullet_Speed_e bullet_speed;
    float yaw;       /* deg (INS 输出) */
    float pitch;     /* deg */
    float roll;      /* deg */
    float yaw_vel;   /* deg/s (GimbalToVision 调试字段, 发送时换算为 rad/s) */
    float pitch_vel; /* deg/s */
} Vision_Send_s;

typedef struct
{
    float battery;
    float life;
    float color;
    float bullet;
    float game_mode;
} Vision_Refree_Send_s;

/* 底盘板 USB 遥测 */
typedef struct
{
    uint32_t now_ms;
    uint8_t mode;
    uint8_t valid;
    uint8_t fault;
    float s;
    float s_dot;
    float phi;
    float phi_dot;
    float pitch;
    float pitch_dot;
    float roll;
    float leg_len[2];
    float leg_swing[2];
    float leg_len_dot[2];
    float leg_swing_dot[2];
    float support[2];
    float trust;
    float ltr;
    float wheel_speed[2];
    float wheel_torque[2];
    float wheel_raw_speed[2]; /* 输出轴 rad/s, 未乘方向修正 (调试/辨识用) */
    float wheel_ripple[2];   /* 最近 100ms 轮速峰峰值 rad/s (1kHz 采样) */
    float lqr_u[4];          /* LQR 输出 [Twl,Twr,Tbl,Tbr], 台架方向测试用 */

    /* 状态机/健康诊断 (2026-12-12, 追加在 VOFA 末尾) */
    uint8_t fsm_estop;       /* 仲裁层 forced 来源 */
    uint8_t fsm_abnormal;    /* 异常锁定 */
    uint8_t hard_stop;       /* 起身安全硬停锁存 */
    uint8_t power_state;     /* FsmPower: DEAD/RESURRECTION/MATURE */
    uint8_t power_ready;     /* SensorSnapshot_PowerReady */
    uint8_t imu_valid;
    uint8_t leg_online_mask;
    uint8_t wheel_online_mask;
    uint8_t mode_rx_seen;    /* 收到过云台板 0x313 */
    uint8_t cmd_chassis_mode;/* 0 = CHASSIS_ZERO_FORCE */
    uint32_t cmd_age_ms;     /* now - cmd_last_ms */
    float power_timer_ms;    /* Resurrection 计时 */
    uint8_t recovery_phase;  /* FsmRecoveryPhase_e */
    uint8_t fall_stop_reason;/* 倒地恢复硬停原因 1..8, 0=无 */
    float chassis_dt_ms;     /* ChassisTask 原始 DWT 周期 (钳位前) */
    uint32_t chassis_loops;  /* ChassisTask 调用计数 */
    uint32_t osc_period_us[2]; /* 倒地恢复 swing_dot 过零全周期 (左/右), µs */
    uint32_t cyccnt;         /* DWT->CYCCNT 快照 */
    uint32_t dwt_us;         /* DWT 时间线 µs 低 32 位 */
    uint32_t body_us;        /* 本次 ChassisTask 任务体耗时 µs */
    uint32_t tick_ms;        /* HAL_GetTick 快照 */
    float joint_tau[4];      /* 恢复关节位置环输出 (active 顺序) */
    float motor_angle[4];    /* 四个 DM 实际电机角 (rad, ID 顺序) */
    float motor_torque[4];   /* 四个 DM 回报电机力矩 (Nm, ID 顺序) */
    uint32_t recovery_exit_bits; /* DrawBack 交接门位图 */
    /* 腿长环力分解调试 (N), [0]=左 [1]=右 */
    float leg_dbg_force[2], leg_dbg_pid[2], leg_dbg_ff[2];
    float leg_dbg_brk[2], leg_dbg_assist[2], leg_dbg_damp[2];
    /* OutputMap 力矩分配调试: m_len(解耦/气弹簧), m_des=m_len+u, m_lim(限幅后),
     * tau_front/rear(限幅/保护后的主动关节力矩, [0]=左 [1]=右) */
    float leg_dbg_m_len[2], leg_dbg_m_des[2], leg_dbg_m_lim[2];
    float leg_dbg_tau_front[2], leg_dbg_tau_rear[2];

    /* DM-IMU 通信状态 */
    uint8_t dmimu_online;
    uint8_t dmimu_ack_code;
    uint32_t dmimu_ack_count;
    uint32_t dmimu_accel_count;
    uint32_t dmimu_gyro_count;
    uint32_t dmimu_euler_count;
    uint32_t dmimu_last_ms;
    uint32_t dmimu_error_count;
    float dmimu_roll;
    float dmimu_pitch;
    float dmimu_yaw;
    float com_mass;
    float com_x;
    float com_y;
    float com_pitch_trim;
    float com_swing_trim;
    float com_confidence;
    uint8_t com_valid;
} Chassis_Host_Feedback_s;

#pragma pack()

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle, void (*application_callback)(void));
Nav_Recv_s *NavInit(UART_HandleTypeDef *_handle);
void VisionProcess(void);
void VisionSend(void);
void VisionSetNavigationMode(uint8_t enabled);
void VisionSetAltitude(float yaw, float pitch, float roll);
void VisionRefree_SetAltitude(float battery, float life, float color, float bullet, float game_mode);
void Vision_Refree_Send(void);
void Vision_Send_All(void);
/* USB 调试模式: 返回当前是否有新鲜的角度目标 (yaw/pitch, deg) */
uint8_t VisionUsbGimbalTargetActive(float *yaw_deg, float *pitch_deg);
/* USB 调试目标的视觉前馈 (deg/s, deg/s^2), 无有效目标时输出0 */
void VisionUsbGimbalTargetFeedforward(float *yaw_vel, float *yaw_acc,
                                      float *pitch_vel, float *pitch_acc);

/* 底盘估计/状态机 -> 主机遥测 */
void ChassisGetHostFeedback(Chassis_Host_Feedback_s *out);

#endif // MASTER_PROCESS_H
