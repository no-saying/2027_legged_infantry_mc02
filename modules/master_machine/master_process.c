/**
 * @file master_process.c
 * @brief 上位机 USB 通信（VCP）
 *
 * 三类用途由编译宏区分:
 *   - CHASSIS_BOARD: 调试参数记录. 接收 "vx,az\n" 及台架命令, 发送 VOFA / S/L/D 遥测;
 *   - GIMBAL_BOARD (默认, 未定义 GIMBAL_DEBUG_ENABLE):
 *       与自瞄上位机通信. 接收二进制 VisionToGimbal 帧 (yaw/yaw_vel/yaw_acc/
 *       pitch/pitch_vel/pitch_acc/mode), 发送二进制 GimbalToVision 帧;
 *   - GIMBAL_BOARD + GIMBAL_DEBUG_ENABLE: 调试参数记录. 接收 "yaw,pitch[,fire]\n"
 *       (角度目标, 可绕过遥控器离线失效保护)、"GT,<yaw_nm>,<pitch_nm>[,<ms>]\n"
 *       (直接力矩辨识)、"GS\n" (停止), 发送 GIM / VIS / GID 文本行.
 */
#include "master_process.h"
#include "robot_def.h"
#include "main.h"
#include "chassis.h"
#include "buzzer.h"
#if defined(GIMBAL_BOARD) && GIMBAL_DEBUG_ENABLE
#include "gimbal_debug.h"
#include "remote_control.h"
#include "robot_cmd.h"
#endif
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(GIMBAL_BOARD) && !GIMBAL_DEBUG_ENABLE
#define USB_ROLE_AIM 1  /* 云台板 USB: 与自瞄上位机通信 */
#else
#define USB_ROLE_DEBUG_LOG 1 /* 底盘板 或 云台板调试宏: USB 调试参数记录 */
#endif

/* 自瞄二进制协议单位: 弧度 (rad, rad/s, rad/s^2);
 * 板内 Vision_Recv_s 沿用 robot_cmd/gimbal 的度制, 在解析/发送边界换算. */
#define AIM_RAD_TO_DEG 57.295779513f
#define AIM_DEG_TO_RAD 0.017453292519943295f

#if USB_ROLE_AIM
/* 自瞄接口二进制协议 (见 doc/gimbal/自瞄.pdf), 上位机侧单位弧度 */
typedef struct __attribute__((packed))
{
    uint8_t head[2];  /* 'V','G' */
    uint8_t mode;     /* 0 不控制, 1 控云台不开火, 2 控云台且开火 */
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint8_t tail;     /* 'V' */
} VisionToGimbal_s;   /* 28 bytes */

typedef struct __attribute__((packed))
{
    uint8_t head[2];  /* 'G','V' */
    uint8_t mode;     /* 0 空闲, 1 自瞄, 2 小符, 3 大符 */
    float yaw;        /* 调试用 */
    float yaw_vel;
    float pitch;
    float pitch_vel;
    float bullet_speed;
    uint16_t bullet_count; /* 累计发弹数 */
    uint8_t tail;     /* 'G' */
} GimbalToVision_s;   /* 26 bytes */
#endif

#define HOST_COMMAND_LINE_MAX 128U
#define HOST_RX_BUFFER_SIZE   256U
#define HOST_TX_BUFFER_SIZE   1024U
#define HOST_COMMAND_TIMEOUT_MS 500U
#define HOST_SEND_PERIOD_MS    20U

static Vision_Recv_s recv_data;
static Vision_Send_s send_data;
static Vision_Refree_Send_s send_data_refree;
static Nav_Recv_s recv_data_nav;
static void (*vision_application_callback)(void);

static uint8_t *vis_recv_buff;
static uint8_t host_rx_buffer[HOST_RX_BUFFER_SIZE];
static volatile uint16_t host_rx_head;
static volatile uint16_t host_rx_tail;
static volatile uint8_t host_rx_overflow;

static char host_command_line[HOST_COMMAND_LINE_MAX];
static uint8_t host_command_length;
static uint8_t host_command_discarding;
static uint8_t host_command_valid;
static uint8_t host_navigation_mode;
static uint32_t host_last_command_ms;
static uint32_t host_last_send_ms;
static uint8_t host_vofa_mode = 1U; /* 默认 VOFA+ FireWater 输出; V,0 退回文本 */
#if defined(GIMBAL_BOARD) && GIMBAL_DEBUG_ENABLE
/* 云台 USB 调试角度目标 (yaw,pitch[,fire] 文本行) 的独立新鲜度状态 */
static uint8_t host_gimbal_target_valid;
static uint32_t host_gimbal_target_ms;
static float host_gimbal_target_yaw_deg;
static float host_gimbal_target_pitch_deg;
#endif
#if USB_ROLE_AIM
static uint8_t aim_rx_frame[sizeof(VisionToGimbal_s)];
static uint8_t aim_rx_idx;
static uint16_t vision_bullet_count;
#endif

static int32_t HostToMilli(float value)
{
    float scaled;
    if (!isfinite(value))
        return 0;
    scaled = value * 1000.0f;
    if (scaled > 2147483000.0f)
        return 2147483000;
    if (scaled < -2147483000.0f)
        return -2147483000;
    return (int32_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

static int32_t HostToMilliMeter(float value)
{
    return HostToMilli(value);
}

static void HostInvalidateCommand(void)
{
    host_command_valid = 0U;
#if defined(GIMBAL_BOARD)
    recv_data.yaw = 0.0f;
    recv_data.pitch = 0.0f;
    recv_data.yaw_vel = 0.0f;
    recv_data.yaw_acc = 0.0f;
    recv_data.pitch_vel = 0.0f;
    recv_data.pitch_acc = 0.0f;
    recv_data.aim_mode = 0U;
    recv_data.fire_tem = 0U;
#if defined(GIMBAL_BOARD) && GIMBAL_DEBUG_ENABLE
    host_gimbal_target_valid = 0U;
#endif
#else
    recv_data.v = 0.0f;
    recv_data.w = 0.0f;
#endif
}

#if USB_ROLE_DEBUG_LOG
static uint8_t HostParseFloat(char **cursor, float *value)
{
    char *end;
    *value = strtof(*cursor, &end);
    if (end == *cursor || !isfinite(*value))
        return 0U;
    while (*end == ' ' || *end == '\t' || *end == '\r')
        end++;
    if (*end == ',')
        *cursor = end + 1;
    else if (*end == '\0')
        *cursor = end;
    else
        return 0U;
    return 1U;
}

static int HostParseEstop(void)
{
    char code;

    if (host_command_length < 3U || host_command_line[1] != ',')
        return 0;
    code = host_command_line[0];
    if (code != 'E' && code != 'e')
        return 0;

    {
        uint8_t was_estop = recv_data.estop;
        recv_data.estop = (strtol(host_command_line + 2, NULL, 10) != 0) ? 1U : 0U;
#ifdef GIMBAL_BOARD
        if (recv_data.estop && !was_estop)
            Buzzer_PlayDefaultMusic();
#endif
    }
#if defined(GIMBAL_BOARD) && GIMBAL_DEBUG_ENABLE
    if (recv_data.estop)
    {
        GimbalDebug_Stop();
        host_gimbal_target_valid = 0U;
    }
#endif
    host_last_command_ms = HAL_GetTick();
    host_command_valid = 1U;
    if (vision_application_callback)
        vision_application_callback();
    return 1;
}

static void HostParseCommand(void)
{
    char *cursor = host_command_line;
    float a, b;

    if (HostParseEstop())
        return;

    /* VOFA+ 模式开关: V,1 进入 / V,0 退出 */
    if ((host_command_line[0] == 'V' || host_command_line[0] == 'v') &&
        host_command_line[1] == ',')
    {
        host_vofa_mode = (strtol(host_command_line + 2, NULL, 10) != 0) ? 1U : 0U;
        host_last_command_ms = HAL_GetTick();
        host_command_valid = 1U;
        if (vision_application_callback)
            vision_application_callback();
        return;
    }

#if defined(GIMBAL_BOARD)
    /* 蜂鸣器音乐 (仅云台板): M,1 播放默认曲目《春日影》, M,0 停止. */
    if ((host_command_line[0] == 'M' || host_command_line[0] == 'm') &&
        host_command_line[1] == ',')
    {
        long on = strtol(host_command_line + 2, NULL, 10);
        if (on)
            Buzzer_PlayDefaultMusic();
        else
            Buzzer_StopMusic();
        host_last_command_ms = HAL_GetTick();
        host_command_valid = 1U;
        if (vision_application_callback)
            vision_application_callback();
        return;
    }
#endif

#if !defined(GIMBAL_BOARD)
    /* 台架力矩测试: W,<左轮Nm>,<右轮Nm>,<ms> */
    if ((host_command_line[0] == 'W' || host_command_line[0] == 'w') &&
        host_command_line[1] == ',')
    {
        char *p = host_command_line + 2;
        float l, r, ms;
        if (HostParseFloat(&p, &l) && HostParseFloat(&p, &r) && HostParseFloat(&p, &ms))
        {
            int k;
            chassis_bench.magic = CHASSIS_BENCH_MAGIC;
            chassis_bench.wheel[0] = l;
            chassis_bench.wheel[1] = r;
            for (k = 0; k < 4; k++)
                chassis_bench.leg[k] = 0.0f;
            chassis_bench.timeout_ms = (uint32_t)(ms > 0.0f ? ms : 200.0f);
            chassis_bench.seq++;
            host_last_command_ms = HAL_GetTick();
            host_command_valid = 1U;
            if (vision_application_callback)
                vision_application_callback();
        }
        return;
    }
    /* 台架四关节力矩: K,<ID1>,<ID2>,<ID3>,<ID4>,<ms> (Nm)
     * 允许同时锁后关节/加载前关节, 走同一个台架模式与超时缓降. */
    if ((host_command_line[0] == 'K' || host_command_line[0] == 'k') &&
        host_command_line[1] == ',')
    {
        char *p = host_command_line + 2;
        float t0 = 0.f, t1 = 0.f, t2 = 0.f, t3 = 0.f, ms = 250.f;
        if (HostParseFloat(&p, &t0) && HostParseFloat(&p, &t1) &&
            HostParseFloat(&p, &t2) && HostParseFloat(&p, &t3) &&
            HostParseFloat(&p, &ms))
        {
            chassis_bench.magic = CHASSIS_BENCH_MAGIC;
            chassis_bench.wheel[0] = chassis_bench.wheel[1] = 0.f;
            chassis_bench.leg[0] = t0;
            chassis_bench.leg[1] = t1;
            chassis_bench.leg[2] = t2;
            chassis_bench.leg[3] = t3;
            chassis_bench.timeout_ms = (uint32_t)(ms > 0.0f ? ms : 250.0f);
            chassis_bench.seq++;
            host_last_command_ms = HAL_GetTick();
            host_command_valid = 1U;
            if (vision_application_callback)
                vision_application_callback();
        }
        return;
    }
    /* 台架力矩测试: J,<id 0..3=ID1..ID4>,<Nm>,<ms> */
    if ((host_command_line[0] == 'J' || host_command_line[0] == 'j') &&
        host_command_line[1] == ',')
    {
        char *p = host_command_line + 2;
        float id, nm, ms;
        if (HostParseFloat(&p, &id) && HostParseFloat(&p, &nm) && HostParseFloat(&p, &ms))
        {
            int k, idx = (int)id;
            chassis_bench.magic = CHASSIS_BENCH_MAGIC;
            chassis_bench.wheel[0] = 0.0f;
            chassis_bench.wheel[1] = 0.0f;
            for (k = 0; k < 4; k++)
                chassis_bench.leg[k] = 0.0f;
            if (idx >= 0 && idx < 4)
                chassis_bench.leg[idx] = nm;
            chassis_bench.timeout_ms = (uint32_t)(ms > 0.0f ? ms : 200.0f);
            chassis_bench.seq++;
            host_last_command_ms = HAL_GetTick();
            host_command_valid = 1U;
            if (vision_application_callback)
                vision_application_callback();
        }
        return;
    }
    /* 台架腿长闭环: H,<左腿长mm>,<右腿长mm>,<ms> */
    if ((host_command_line[0] == 'H' || host_command_line[0] == 'h') &&
        host_command_line[1] == ',')
    {
        char *p = host_command_line + 2;
        float l0, l1, ms;
        if (HostParseFloat(&p, &l0) && HostParseFloat(&p, &l1) && HostParseFloat(&p, &ms))
        {
            chassis_legtest.magic = CHASSIS_LEGTEST_MAGIC;
            chassis_legtest.leg_len[0] = l0 * 0.001f;
            chassis_legtest.leg_len[1] = l1 * 0.001f;
            /* ms=0 表示持续保持腿长(直到急停 E,1 或再次发 H) */
            chassis_legtest.timeout_ms = (uint32_t)(ms > 0.0f ? ms : 0U);
            chassis_legtest.seq++;
            host_last_command_ms = HAL_GetTick();
            host_command_valid = 1U;
            if (vision_application_callback)
                vision_application_callback();
        }
        return;
    }
    /* 台架 LQR 方向测试: L,<pitch参考deg>,<摆角参考deg>,<ms> */
    if ((host_command_line[0] == 'L' || host_command_line[0] == 'l') &&
        host_command_line[1] == ',')
    {
        char *p = host_command_line + 2;
        float pitch, swing, ms;
        if (HostParseFloat(&p, &pitch) && HostParseFloat(&p, &swing) && HostParseFloat(&p, &ms))
        {
            if (pitch > 10.0f) pitch = 10.0f;
            if (pitch < -10.0f) pitch = -10.0f;
            if (swing > 15.0f) swing = 15.0f;
            if (swing < -15.0f) swing = -15.0f;
            chassis_lqrtest.magic = CHASSIS_LQRTEST_MAGIC;
            chassis_lqrtest.pitch_ref_deg = pitch;
            chassis_lqrtest.swing_ref_deg = swing;
            chassis_lqrtest.timeout_ms = (uint32_t)(ms > 0.0f ? ms : 2000.0f);
            chassis_lqrtest.seq++;
            host_last_command_ms = HAL_GetTick();
            host_command_valid = 1U;
            if (vision_application_callback)
                vision_application_callback();
        }
        return;
    }
    /* 台架轮子速度环: S,<左rad/s>,<右rad/s>,<ms> (输出轴角速度, 与轮毂辨识一致) */
    if ((host_command_line[0] == 'S' || host_command_line[0] == 's') &&
        host_command_line[1] == ',')
    {
        char *p = host_command_line + 2;
        float l, r, ms;
        if (HostParseFloat(&p, &l) && HostParseFloat(&p, &r) && HostParseFloat(&p, &ms))
        {
            chassis_wheelspeed.magic = CHASSIS_WHEELSPEED_MAGIC;
            if (l > 30.0f) l = 30.0f;
            if (l < -30.0f) l = -30.0f;
            if (r > 30.0f) r = 30.0f;
            if (r < -30.0f) r = -30.0f;
            chassis_wheelspeed.speed[0] = l;
            chassis_wheelspeed.speed[1] = r;
            chassis_wheelspeed.timeout_ms = (uint32_t)(ms > 0.0f ? ms : 2000.0f);
            chassis_wheelspeed.seq++;
            host_last_command_ms = HAL_GetTick();
            host_command_valid = 1U;
            if (vision_application_callback)
                vision_application_callback();
        }
        return;
    }
    /* 台架只开气弹簧补偿: C,1 开 / C,0 关 (不 arm, 不跑任何环) */
    if ((host_command_line[0] == 'C' || host_command_line[0] == 'c') &&
        host_command_line[1] == ',')
    {
        chassis_gas_comp_only =
            (strtol(host_command_line + 2, NULL, 10) != 0) ? 1U : 0U;
        host_last_command_ms = HAL_GetTick();
        host_command_valid = 1U;
        if (vision_application_callback)
            vision_application_callback();
        return;
    }
    /* 台架电机角 PD 保持: P,<id 0..3>,<kp>,<kd>,<ms>,<latch> (固件 1kHz) */
    if ((host_command_line[0] == 'P' || host_command_line[0] == 'p') &&
        host_command_line[1] == ',')
    {
        char *p = host_command_line + 2;
        float id = 3.f, kp = 0.f, kd = 0.f, ms = 1000.f, latch = 0.f;
        float target = 0.f;
        int has_target = 0;
        float torque_limit = 0.f, release_target = 0.f, release_rate = 0.f;
        int has_release_target = 0;
        if (HostParseFloat(&p, &id) && HostParseFloat(&p, &kp) &&
            HostParseFloat(&p, &kd) && HostParseFloat(&p, &ms) &&
            HostParseFloat(&p, &latch))
        {
            has_target = HostParseFloat(&p, &target) ? 1 : 0;
            if (has_target && HostParseFloat(&p, &torque_limit))
                has_release_target = HostParseFloat(&p, &release_target) &&
                                     HostParseFloat(&p, &release_rate) &&
                                     isfinite(release_target) &&
                                     isfinite(release_rate) && release_rate > 0.f;
            uint8_t hid = (uint8_t)(id < 0.f ? 0.f : (id > 3.f ? 3.f : id));
            chassis_hold[hid].magic = CHASSIS_HOLD_MAGIC;
            chassis_hold[hid].id = hid;
            chassis_hold[hid].kp = kp;
            chassis_hold[hid].kd = kd;
            chassis_hold[hid].timeout_ms = (uint32_t)(ms > 0.f ? ms : 1000.f);
            chassis_hold[hid].latch = (latch != 0.f) ? 1U : 0U;
            chassis_hold[hid].target = target;
            chassis_hold[hid].has_target = (uint8_t)has_target;
            chassis_hold[hid].torque_limit = torque_limit;
            chassis_hold[hid].release_target = release_target;
            chassis_hold[hid].release_rate = release_rate;
            chassis_hold[hid].has_release_target = (uint8_t)has_release_target;
            chassis_hold[hid].seq++;
            host_last_command_ms = HAL_GetTick();
            host_command_valid = 1U;
            if (vision_application_callback)
                vision_application_callback();
        }
        return;
    }
    /* 主控制平衡使能: B,1 使能 / B,0 关闭 (默认关, 台架安全) */
    if ((host_command_line[0] == 'B' || host_command_line[0] == 'b') &&
        host_command_line[1] == ',')
    {
        chassis_balance_arm = (strtol(host_command_line + 2, NULL, 10) != 0) ? 1U : 0U;
        host_last_command_ms = HAL_GetTick();
        host_command_valid = 1U;
        if (vision_application_callback)
            vision_application_callback();
        return;
    }
    /* 轮毂辨识: WI,<mode>,<side>[,<amp>]
     * mode 0=停止 1=摩擦扫点(速度环) 2=速度阶跃; side 0=左 1=右 2=双; amp 阶跃幅值 rad/s */
    if ((host_command_line[0] == 'W' || host_command_line[0] == 'w') &&
        host_command_line[1] == 'I' && host_command_line[2] == ',')
    {
        char *p = host_command_line + 3;
        float mode = 0.0f, side = 2.0f, amp = 1.0f;
        HostParseFloat(&p, &mode);
        HostParseFloat(&p, &side);
        HostParseFloat(&p, &amp);
        ChassisWheelIdentCommand((uint8_t)mode, (uint8_t)side, amp);
        host_last_command_ms = HAL_GetTick();
        host_command_valid = 1U;
        if (vision_application_callback)
            vision_application_callback();
        return;
    }
    /* 台架髋关节(摆角)闭环: T,<左摆角deg>,<右摆角deg>,<ms> (竖直=0) */
    if ((host_command_line[0] == 'T' || host_command_line[0] == 't') &&
        host_command_line[1] == ',')
    {
        char *p = host_command_line + 2;
        float l, r, ms;
        if (HostParseFloat(&p, &l) && HostParseFloat(&p, &r) && HostParseFloat(&p, &ms))
        {
            if (l > 45.0f) l = 45.0f;
            if (l < -45.0f) l = -45.0f;
            if (r > 45.0f) r = 45.0f;
            if (r < -45.0f) r = -45.0f;
            chassis_hiptest.magic = CHASSIS_HIPTEST_MAGIC;
            chassis_hiptest.swing_deg[0] = l;
            chassis_hiptest.swing_deg[1] = r;
            chassis_hiptest.timeout_ms = (uint32_t)(ms > 0.0f ? ms : 2000.0f);
            chassis_hiptest.seq++;
            host_last_command_ms = HAL_GetTick();
            host_command_valid = 1U;
            if (vision_application_callback)
                vision_application_callback();
        }
        return;
    }
#endif

#if defined(GIMBAL_BOARD)
#if GIMBAL_DEBUG_ENABLE
    /* 云台辨识/调试: GT,<yaw_nm>,<pitch_nm>[,<ms>] 直接力矩; GS 停止 */
    if ((host_command_line[0] == 'G' || host_command_line[0] == 'g') &&
        (host_command_line[1] == 'T' || host_command_line[1] == 't') &&
        host_command_line[2] == ',')
    {
        char *p = host_command_line + 3;
        float ty = 0.0f, tp = 0.0f, ms = (float)GIMBAL_DEBUG_TIMEOUT_DEFAULT_MS;
        if (HostParseFloat(&p, &ty) && HostParseFloat(&p, &tp))
        {
            if (!HostParseFloat(&p, &ms))
                ms = (float)GIMBAL_DEBUG_TIMEOUT_DEFAULT_MS;
            GimbalDebug_CommandTorque(ty, tp,
                (ms > 0.0f) ? (uint32_t)(ms + 0.5f) : GIMBAL_DEBUG_TIMEOUT_DEFAULT_MS);
            host_gimbal_target_valid = 0U;
            host_last_command_ms = HAL_GetTick();
            host_command_valid = 1U;
            if (vision_application_callback)
                vision_application_callback();
        }
        return;
    }
    if ((host_command_line[0] == 'G' || host_command_line[0] == 'g') &&
        (host_command_line[1] == 'R' || host_command_line[1] == 'r'))
    {
        GimbalDebug_RequestRegisterDump();
        host_last_command_ms = HAL_GetTick();
        host_command_valid = 1U;
        return;
    }
    if ((host_command_line[0] == 'G' || host_command_line[0] == 'g') &&
        (host_command_line[1] == 'S' || host_command_line[1] == 's'))
    {
        GimbalDebug_Stop();
        host_gimbal_target_valid = 0U;
        host_last_command_ms = HAL_GetTick();
        host_command_valid = 1U;
        return;
    }
#endif /* GIMBAL_DEBUG_ENABLE */
    if (!HostParseFloat(&cursor, &a) || !HostParseFloat(&cursor, &b))
        return;
    if (fabsf(a) > 180.0f || b > PITCH_MAX_ANGLE || b < PITCH_MIN_ANGLE)
        return;
    recv_data.yaw = a;
    recv_data.pitch = b;
    recv_data.fire_tem = (uint8_t)strtol(cursor, NULL, 10);
    if (recv_data.fire_tem > 1U)
        recv_data.fire_tem = 1U;
#if GIMBAL_DEBUG_ENABLE
    host_gimbal_target_valid = 1U;
    host_gimbal_target_ms = HAL_GetTick();
    host_gimbal_target_yaw_deg = a;
    host_gimbal_target_pitch_deg = b;
#endif
#else
    if (!HostParseFloat(&cursor, &a) || !HostParseFloat(&cursor, &b))
        return;
    if (fabsf(a) > 2.0f || fabsf(b) > 10.0f)
        return;
    recv_data.v = a;
    recv_data.w = b;
#endif

    host_last_command_ms = HAL_GetTick();
    host_command_valid = 1U;
    if (vision_application_callback)
        vision_application_callback();
}

#endif /* USB_ROLE_DEBUG_LOG */

static uint8_t HostReadByte(uint8_t *byte)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (host_rx_tail == host_rx_head)
    {
        if (primask == 0U)
            __enable_irq();
        return 0U;
    }
    *byte = host_rx_buffer[host_rx_tail];
    host_rx_tail = (uint16_t)((host_rx_tail + 1U) % HOST_RX_BUFFER_SIZE);
    if (primask == 0U)
        __enable_irq();
    return 1U;
}

static void HostRecoverRxOverflow(void)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t overflowed;

    __disable_irq();
    overflowed = host_rx_overflow;
    if (overflowed)
    {
        host_rx_overflow = 0U;
        host_rx_tail = host_rx_head;
    }
    if (primask == 0U)
        __enable_irq();

    if (overflowed)
    {
        host_command_length = 0U;
        host_command_discarding = 1U;
    }
}

static void DecodeVision(uint16_t len)
{
    uint16_t index;
    if (vis_recv_buff == NULL)
        return;
    for (index = 0U; index < len; index++)
    {
        uint16_t next = (uint16_t)((host_rx_head + 1U) % HOST_RX_BUFFER_SIZE);
        if (next == host_rx_tail)
        {
            host_rx_overflow = 1U;
            break;
        }
        host_rx_buffer[host_rx_head] = vis_recv_buff[index];
        host_rx_head = next;
    }
}

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle, void (*application_callback)(void))
{
    USB_Init_Config_s conf = {
        .tx_cbk = NULL,
        .rx_cbk = DecodeVision
    };

    (void)_handle;
    vision_application_callback = application_callback;
    memset(&recv_data, 0, sizeof(recv_data));
    memset(&send_data, 0, sizeof(send_data));
    host_rx_head = 0U;
    host_rx_tail = 0U;
    host_rx_overflow = 0U;
    host_command_length = 0U;
    host_command_discarding = 0U;
    host_command_valid = 0U;
    host_navigation_mode = 0U;
#if USB_ROLE_AIM
    aim_rx_idx = 0U;
#endif
    host_last_command_ms = HAL_GetTick();
    host_last_send_ms = host_last_command_ms;
    vis_recv_buff = USBInit(conf);
    return &recv_data;
}

Nav_Recv_s *NavInit(UART_HandleTypeDef *_handle)
{
    (void)_handle;
    memset(&recv_data_nav, 0, sizeof(recv_data_nav));
    return &recv_data_nav;
}

#if USB_ROLE_AIM
/* 解析二进制 VisionToGimbal 帧流 (28 字节: 'V','G', mode, 6*float, 'V') */
static void AimProcessFrames(void)
{
    uint8_t byte;

    while (HostReadByte(&byte))
    {
        if (aim_rx_idx == 0U)
        {
            if (byte == 'V')
            {
                aim_rx_frame[0] = byte;
                aim_rx_idx = 1U;
            }
            continue;
        }
        if (aim_rx_idx == 1U)
        {
            if (byte == 'G')
            {
                aim_rx_frame[1] = byte;
                aim_rx_idx = 2U;
            }
            else
            {
                aim_rx_idx = (byte == 'V') ? 1U : 0U;
            }
            continue;
        }
        aim_rx_frame[aim_rx_idx++] = byte;
        if (aim_rx_idx < (uint8_t)sizeof(VisionToGimbal_s))
            continue;
        aim_rx_idx = 0U;

        VisionToGimbal_s f;
        memcpy(&f, aim_rx_frame, sizeof(f));
        if (f.tail != 'V' || f.mode > 2U)
            continue;
        if (!isfinite(f.yaw) || !isfinite(f.pitch) ||
            !isfinite(f.yaw_vel) || !isfinite(f.yaw_acc) ||
            !isfinite(f.pitch_vel) || !isfinite(f.pitch_acc))
            continue;

        if (f.mode == 0U)
        {
            /* 不控制: 清参考, robot_cmd 通过 yaw/pitch 为 0 判定无视觉目标 */
            recv_data.yaw = 0.0f;
            recv_data.pitch = 0.0f;
            recv_data.yaw_vel = 0.0f;
            recv_data.yaw_acc = 0.0f;
            recv_data.pitch_vel = 0.0f;
            recv_data.pitch_acc = 0.0f;
            recv_data.fire_tem = 0U;
            recv_data.aim_mode = 0U;
            recv_data.fire_mode = NO_FIRE;
        }
        else
        {
            /* 上位机协议单位为弧度, 板内 robot_cmd/gimbal 沿角度制 */
            recv_data.yaw = f.yaw * AIM_RAD_TO_DEG;
            recv_data.pitch = f.pitch * AIM_RAD_TO_DEG;
            recv_data.yaw_vel = f.yaw_vel * AIM_RAD_TO_DEG;
            recv_data.yaw_acc = f.yaw_acc * AIM_RAD_TO_DEG;
            recv_data.pitch_vel = f.pitch_vel * AIM_RAD_TO_DEG;
            recv_data.pitch_acc = f.pitch_acc * AIM_RAD_TO_DEG;
            recv_data.aim_mode = f.mode;
            recv_data.fire_tem = (f.mode == 2U) ? 1U : 0U;
            recv_data.fire_mode = (f.mode == 2U) ? AUTO_FIRE : AUTO_AIM;
        }
        host_last_command_ms = HAL_GetTick();
        host_command_valid = 1U;
        if (vision_application_callback)
            vision_application_callback();
    }
}
#endif

void VisionProcess(void)
{
#if USB_ROLE_AIM
    HostRecoverRxOverflow();
    AimProcessFrames();
#else
    uint8_t byte;

    HostRecoverRxOverflow();
    for (;;)
    {
        HostRecoverRxOverflow();
        if (!HostReadByte(&byte))
            break;

        if (host_command_discarding)
        {
            if (byte == '\n')
            {
                host_command_discarding = 0U;
                host_command_length = 0U;
            }
            continue;
        }

        if (byte == '\n')
        {
            if (host_command_length > 0U)
            {
                if (host_command_line[host_command_length - 1U] == '\r')
                    host_command_length--;
                host_command_line[host_command_length] = '\0';
                HostParseCommand();
            }
            host_command_length = 0U;
        }
        else if (host_command_length < HOST_COMMAND_LINE_MAX - 1U)
        {
            host_command_line[host_command_length++] = (char)byte;
        }
        else
        {
            host_command_length = 0U;
            host_command_discarding = 1U;
        }
    }
#endif

    if (host_command_valid &&
        HAL_GetTick() - host_last_command_ms > HOST_COMMAND_TIMEOUT_MS)
        HostInvalidateCommand();
}

void VisionSend(void)
{
#if USB_ROLE_AIM
    /* 二进制 GimbalToVision 帧 (26 字节): 'G','V', mode, yaw, yaw_vel,
     * pitch, pitch_vel, bullet_speed, bullet_count, 'G'. */
    GimbalToVision_s out;
    memset(&out, 0, sizeof(out));
    out.head[0] = 'G';
    out.head[1] = 'V';
    out.mode = (recv_data.aim_mode != 0U) ? 1U : 0U; /* 1=自瞄, 0=空闲 */
    /* send_data 为度制 (INS 输出), 上位机协议单位弧度 */
    out.yaw = send_data.yaw * AIM_DEG_TO_RAD;
    out.yaw_vel = send_data.yaw_vel * AIM_DEG_TO_RAD;
    out.pitch = send_data.pitch * AIM_DEG_TO_RAD;
    out.pitch_vel = send_data.pitch_vel * AIM_DEG_TO_RAD;
    out.bullet_speed = send_data.bullet_speed;
    out.bullet_count = vision_bullet_count;
    out.tail = 'G';
    (void)USBTransmit((uint8_t *)&out, (uint16_t)sizeof(out));
#else
    char buffer[HOST_TX_BUFFER_SIZE];
    uint32_t now = HAL_GetTick();
    int length = 0;

    if (!host_vofa_mode && (now - host_last_send_ms < HOST_SEND_PERIOD_MS))
        return;
    host_last_send_ms = now;

#if defined(GIMBAL_BOARD)
    length = snprintf(buffer, sizeof(buffer),
                      "GIM,%lu,%ld,%ld,%ld\r\n",
                      (unsigned long)now,
                      (long)HostToMilli(send_data.yaw),
                      (long)HostToMilli(send_data.pitch),
                      (long)HostToMilli(send_data.roll));
    if (length > 0 && length < (int)sizeof(buffer))
    {
        length += snprintf(buffer + length, sizeof(buffer) - (size_t)length,
                           "VIS,%lu,%ld,%ld,%u\r\n",
                           (unsigned long)now,
                           (long)HostToMilli(recv_data.yaw),
                           (long)HostToMilli(recv_data.pitch),
                           (unsigned int)recv_data.fire_tem);
    }
#if GIMBAL_DEBUG_ENABLE
    /* 辨识遥测 GID (100 Hz): 角度/陀螺仪/关节位置速度/力矩 */
    {
        static uint32_t last_gid_ms;
        if ((uint32_t)(now - last_gid_ms) >= 10U &&
            length > 0 && length < (int)sizeof(buffer))
        {
            GimbalDebugSample_s gs;
            last_gid_ms = now;
            GimbalDebug_GetSample(&gs);
            length += snprintf(buffer + length, sizeof(buffer) - (size_t)length,
                "GID,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%u\r\n",
                (unsigned long)now,
                (long)HostToMilli(gs.imu_yaw_total_deg),
                (long)HostToMilli(gs.imu_pitch_deg),
                (long)HostToMilli(gs.imu_roll_deg),
                (long)HostToMilli(gs.gyro_rads[0]),
                (long)HostToMilli(gs.gyro_rads[1]),
                (long)HostToMilli(gs.gyro_rads[2]),
                (long)HostToMilli(gs.yaw_pos_rad),
                (long)HostToMilli(gs.yaw_vel_rads),
                (long)HostToMilli(gs.yaw_torque_ref_nm),
                (long)HostToMilli(gs.yaw_torque_out_nm),
                (long)HostToMilli(gs.pitch_pos_rad),
                (long)HostToMilli(gs.pitch_vel_rads),
                (long)HostToMilli(gs.pitch_torque_ref_nm),
                (long)HostToMilli(gs.pitch_torque_out_nm),
                (long)HostToMilli(gs.yaw_speed_ref),
                (unsigned int)gs.yaw_online,
                (unsigned int)gs.pitch_online,
                (unsigned int)gs.debug_torque_active);
        }
    }
    {
        static uint32_t last_rc_ms;
        if ((uint32_t)(now - last_rc_ms) >= 20U &&
            length > 0 && length < (int)sizeof(buffer))
        {
            const RC_ctrl_t *rc = RemoteControlGetData();
            int sw_l = 0, sw_r = 0;
            if (rc != NULL)
            {
#if defined(DBUS) || defined(SBUS)
                sw_l = rc->rc.switch_left;
                sw_r = rc->rc.switch_right;
#else
                sw_l = rc->rc.switch_m;
                sw_r = rc->rc.button_stop;
#endif
            }
            last_rc_ms = now;
            length += snprintf(buffer + length, sizeof(buffer) - (size_t)length,
                "RCD,%lu,%u,%d,%d,%d,%d,%d,%d,%d\r\n",
                (unsigned long)now,
                (unsigned int)(RemoteControlIsOnline() ? 1U : 0U),
                (int)(rc != NULL ? rc->rc.rocker_r_ : 0),
                (int)(rc != NULL ? rc->rc.rocker_r1 : 0),
                (int)(rc != NULL ? rc->rc.rocker_l_ : 0),
                (int)(rc != NULL ? rc->rc.rocker_l1 : 0),
                sw_l, sw_r,
                (int)(rc != NULL ? rc->rc.dial : 0));
#ifdef SBUS
            /* SBUS 开关原始通道 (RCD 的 sw/dial 字段不再由旧阈值合成):
             * SA=a4 SB=a5 SF=a7 SD=a8 SH=a9 LS=a11 RS=a12 */
            if (rc != NULL && length > 0 &&
                length < (int)sizeof(buffer) - 64)
            {
                length += snprintf(buffer + length,
                    sizeof(buffer) - (size_t)length,
                    "RCS,%lu,%d,%d,%d,%d,%d,%d,%d\r\n",
                    (unsigned long)now,
                    (int)rc->rc.a[4], (int)rc->rc.a[5],
                    (int)rc->rc.a[7], (int)rc->rc.a[8],
                    (int)rc->rc.a[9], (int)rc->rc.a[11],
                    (int)rc->rc.a[12]);
            }
            {
                RobotCmdDebug_s ds;
                RobotCMD_GetDebugStatus(&ds);
                if (length > 0 && length < (int)sizeof(buffer) - 96)
                {
                    length += snprintf(buffer + length,
                        sizeof(buffer) - (size_t)length,
                        "RCR,%lu,%u,%u,%d,%d,%u,%u,%u,%u,%u,%u,%u\r\n",
                        (unsigned long)now,
                        (unsigned int)ds.online, (unsigned int)ds.robot_state,
                        (int)ds.sd_now, (int)ds.sd_last, (unsigned int)ds.sd_init,
                        (unsigned int)ds.recovery_request,
                        (unsigned int)ds.step_request,
                        (unsigned int)ds.recovery_pulse,
                        (unsigned int)ds.step_pulse,
                        (unsigned int)ds.leg_target_mm,
                        (unsigned int)ds.tx_motion_flags);
                }
            }
            {
                static uint32_t last_rcf_ms;
                if ((uint32_t)(now - last_rcf_ms) >= 100U &&
                    length > 0 && length < (int)sizeof(buffer) - 160)
                {
                    uint8_t raw[25];
                    RemoteControlGetRawFrame(raw);
                    last_rcf_ms = now;
                    length += snprintf(buffer + length,
                        sizeof(buffer) - (size_t)length,
                        "RCF,%lu,%u,%u,%u,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\r\n",
                        (unsigned long)now,
                        (unsigned int)raw[0], (unsigned int)raw[23],
                        (unsigned int)raw[24],
                        (unsigned long)RemoteControlGetRxCount(),
                        (unsigned long)RemoteControlGetFailsafeCount(),
                        (unsigned int)raw[1], (unsigned int)raw[2],
                        (unsigned int)raw[3], (unsigned int)raw[4],
                        (unsigned int)raw[5], (unsigned int)raw[10],
                        (unsigned int)raw[11], (unsigned int)raw[16],
                        (unsigned int)raw[17], (unsigned int)raw[18]);
                }
            }
#endif
        }
    }
    {
        float regs[6];
        if (GimbalDebug_TakeRegisterDump(regs) &&
            length > 0 && length < (int)sizeof(buffer))
        {
            length += snprintf(buffer + length, sizeof(buffer) - (size_t)length,
                "GREG,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
                (long)HostToMilli(regs[0]), (long)HostToMilli(regs[1]), (long)HostToMilli(regs[2]),
                (long)HostToMilli(regs[3]), (long)HostToMilli(regs[4]), (long)HostToMilli(regs[5]));
        }
    }
#endif
#else
    if (host_vofa_mode)
    {
        Chassis_Host_Feedback_s fb;
        ChassisGetHostFeedback(&fb);
        /* VOFA+ FireWater: 纯 CSV, 通道顺序见 BENCH_CHECKLIST.md */
        length = snprintf(
            buffer, sizeof(buffer),
            "%.0f,%.0f,%.0f,%.0f,%.3f,%.2f,%.3f,%.3f,"
            "%.1f,%.1f,%.2f,%.2f,%.1f,%.1f,%.3f,%.1f,%.1f,%.3f,"
            "%.3f,%.3f,%.3f,%.3f,"
            "%.3f,%.3f,%.3f,%.3f,"
            "%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.3f,%.3f,%.3f,%.3f,%.0f,"
            "%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,"
            "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
            "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
            "%.3f,%.4f,%.4f,%.4f,%.4f,%.2f,%.0f\n",
            (double)fb.mode,
            (double)fb.valid,
            (double)fb.fault,
            (double)(recv_data.estop ? 1.0f : 0.0f),
            (double)(fb.pitch * 57.2957795f),
            (double)(fb.pitch_dot * 57.2957795f),
            (double)(fb.roll * 57.2957795f),
            (double)fb.s_dot,
            (double)(fb.leg_len[0] * 1000.0f),
            (double)(fb.leg_len[1] * 1000.0f),
            (double)(fb.leg_swing[0] * 57.2957795f),
            (double)(fb.leg_swing[1] * 57.2957795f),
            (double)(fb.leg_len_dot[0] * 1000.0f),
            (double)(fb.leg_len_dot[1] * 1000.0f),
            (double)fb.trust,
            (double)fb.support[0],
            (double)fb.support[1],
            (double)fb.ltr,
            (double)fb.wheel_raw_speed[0],
            (double)fb.wheel_raw_speed[1],
            (double)fb.wheel_ripple[0],
            (double)fb.wheel_ripple[1],
            (double)fb.lqr_u[0],
            (double)fb.lqr_u[1],
            (double)fb.lqr_u[2],
            (double)fb.lqr_u[3],
            (double)fb.fsm_estop,
            (double)fb.fsm_abnormal,
            (double)fb.hard_stop,
            (double)fb.power_state,
            (double)fb.power_ready,
            (double)fb.imu_valid,
            (double)fb.leg_online_mask,
            (double)fb.wheel_online_mask,
            (double)fb.mode_rx_seen,
            (double)fb.cmd_chassis_mode,
            (double)fb.cmd_age_ms,
            (double)fb.power_timer_ms,
            (double)fb.recovery_phase,
            (double)fb.fall_stop_reason,
            (double)(fb.chassis_dt_ms * 1000.0f),
            (double)fb.chassis_loops,
            (double)fb.osc_period_us[0],
            (double)fb.osc_period_us[1],
            (double)fb.cyccnt,
            (double)fb.dwt_us,
            (double)fb.body_us,
            (double)fb.tick_ms,
            (double)fb.joint_tau[0], (double)fb.joint_tau[1],
            (double)fb.joint_tau[2], (double)fb.joint_tau[3],
            (double)fb.recovery_exit_bits,
            (double)fb.leg_dbg_force[0], (double)fb.leg_dbg_force[1],
            (double)fb.leg_dbg_pid[0], (double)fb.leg_dbg_pid[1],
            (double)fb.leg_dbg_ff[0], (double)fb.leg_dbg_ff[1],
            (double)fb.leg_dbg_brk[0], (double)fb.leg_dbg_brk[1],
            (double)fb.leg_dbg_assist[0], (double)fb.leg_dbg_assist[1],
            (double)fb.leg_dbg_damp[0], (double)fb.leg_dbg_damp[1],
            (double)fb.motor_angle[0], (double)fb.motor_angle[1],
            (double)fb.motor_angle[2], (double)fb.motor_angle[3],
            (double)fb.motor_torque[0], (double)fb.motor_torque[1],
            (double)fb.motor_torque[2], (double)fb.motor_torque[3],
            (double)fb.leg_dbg_m_len[0], (double)fb.leg_dbg_m_len[1],
            (double)fb.leg_dbg_m_des[0], (double)fb.leg_dbg_m_des[1],
            (double)fb.leg_dbg_m_lim[0], (double)fb.leg_dbg_m_lim[1],
            (double)fb.leg_dbg_tau_front[0], (double)fb.leg_dbg_tau_front[1],
            (double)fb.leg_dbg_tau_rear[0], (double)fb.leg_dbg_tau_rear[1],
            (double)fb.com_mass, (double)fb.com_x, (double)fb.com_y,
            (double)fb.com_pitch_trim, (double)fb.com_swing_trim,
            (double)fb.com_confidence, (double)fb.com_valid);
    }
    else
    {
        Chassis_Host_Feedback_s fb;
        ChassisGetHostFeedback(&fb);
        length = snprintf(
            buffer, sizeof(buffer),
            "S,%lu,%u,%u,%u,%u,%ld,%ld,%ld,%ld,%ld\r\n",
            (unsigned long)now,
            (unsigned int)fb.mode,
            (unsigned int)fb.valid,
            (unsigned int)fb.fault,
            (unsigned int)(recv_data.estop ? 1U : 0U),
            (long)HostToMilli(fb.s),
            (long)HostToMilli(fb.s_dot),
            (long)HostToMilli(fb.phi),
            (long)HostToMilli(fb.pitch),
            (long)HostToMilli(fb.roll));
        if (length > 0 && length < (int)sizeof(buffer))
            length += snprintf(
                buffer + length, sizeof(buffer) - (size_t)length,
                "L,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
                (unsigned long)now,
                (long)HostToMilliMeter(fb.leg_len[0]),
                (long)HostToMilliMeter(fb.leg_len[1]),
                (long)HostToMilli(fb.leg_swing[0]),
                (long)HostToMilli(fb.leg_swing[1]),
                (long)HostToMilliMeter(fb.leg_len_dot[0]),
                (long)HostToMilliMeter(fb.leg_len_dot[1]),
                (long)HostToMilli(fb.leg_swing_dot[0]),
                (long)HostToMilli(fb.leg_swing_dot[1]));
        if (length > 0 && length < (int)sizeof(buffer))
            length += snprintf(
                buffer + length, sizeof(buffer) - (size_t)length,
                "D,%lu,%ld,%ld,%ld,%ld,%ld\r\n",
                (unsigned long)now,
                (long)HostToMilli(fb.trust),
                (long)HostToMilli(fb.support[0]),
                (long)HostToMilli(fb.support[1]),
                (long)HostToMilli(fb.ltr),
                (long)HostToMilli(fb.wheel_torque[0]));
        if (length > 0 && length < (int)sizeof(buffer))
            length += snprintf(
                buffer + length, sizeof(buffer) - (size_t)length,
                "DMU,%lu,%u,%u,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld\r\n",
                (unsigned long)now,
                (unsigned int)fb.dmimu_online,
                (unsigned int)fb.dmimu_ack_code,
                (unsigned long)fb.dmimu_ack_count,
                (unsigned long)fb.dmimu_accel_count,
                (unsigned long)fb.dmimu_gyro_count,
                (unsigned long)fb.dmimu_euler_count,
                (unsigned long)fb.dmimu_error_count,
                (long)HostToMilli(fb.dmimu_roll),
                (long)HostToMilli(fb.dmimu_pitch),
                (long)HostToMilli(fb.dmimu_yaw));
    }
#endif

    if (length <= 0 || length >= (int)sizeof(buffer))
        return;
    (void)USBTransmit((uint8_t *)buffer, (uint16_t)length);
#endif /* USB_ROLE_AIM */
}

void VisionSetNavigationMode(uint8_t enabled)
{
    host_navigation_mode = enabled ? 1U : 0U;
}

uint8_t VisionUsbGimbalTargetActive(float *yaw_deg, float *pitch_deg)
{
#if defined(GIMBAL_BOARD) && GIMBAL_DEBUG_ENABLE
    if (!host_gimbal_target_valid)
        return 0U;
    if ((uint32_t)(HAL_GetTick() - host_gimbal_target_ms) > HOST_COMMAND_TIMEOUT_MS)
    {
        host_gimbal_target_valid = 0U;
        return 0U;
    }
    if (yaw_deg != 0)
        *yaw_deg = host_gimbal_target_yaw_deg;
    if (pitch_deg != 0)
        *pitch_deg = host_gimbal_target_pitch_deg;
    return 1U;
#else
    (void)yaw_deg;
    (void)pitch_deg;
    return 0U;
#endif
}

void VisionSetAltitude(float yaw, float pitch, float roll)
{
    send_data.yaw = yaw;
    send_data.pitch = pitch;
    send_data.roll = roll;
}

void VisionRefree_SetAltitude(float battery, float life, float color, float bullet, float game_mode)
{
    send_data_refree.battery = battery;
    send_data_refree.life = life;
    send_data_refree.color = color;
    send_data_refree.bullet = bullet;
    send_data_refree.game_mode = game_mode;
}

void Vision_Refree_Send(void)
{
    /* 简化版不再发送裁判/ RFID 数据 */
}

void Vision_Send_All(void)
{
    VisionSend();
}
