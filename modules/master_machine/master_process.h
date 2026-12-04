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

typedef enum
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

/* USB 接收: 底盘板解析 vx,az; 云台板解析 yaw,pitch[,fire] */
typedef struct
{
    Fire_Mode_e fire_mode;
    Target_State_e target_state;
    Target_Type_e target_type;
    float yaw;
    float pitch;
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
    float yaw;
    float pitch;
    float roll;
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

/* 底盘估计/状态机 -> 主机遥测 */
void ChassisGetHostFeedback(Chassis_Host_Feedback_s *out);

#endif // MASTER_PROCESS_H
