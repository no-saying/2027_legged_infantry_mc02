/**
 * @file wheel_ident.h
 * @brief 轮毂 (M3508+C620) 辨识激励与采集
 *
 * 换新减速箱后重测摩擦模型与速度环参数。辨识分两步:
 *   1) STRIBECK : 速度环闭环, 按对数速度点扫描, 稳态记录 (速度, 速度环输出力矩),
 *                拟合 Stribeck 摩擦模型 c/fs/ws/b (正反各一套)。
 *   2) SPEED_STEP: 速度环阶跃, 记录速度瞬态响应, 拟合速度环 Kp/Ki/Kd。
 *
 * 数据通过 SEGGER RTT channel 0 流式输出 CSV, 由 tools/wheel_ident/ 解析拟合。
 * 辨识期间电机 outer_loop=SPEED_LOOP, 关闭摩擦前馈, speed_loop_hold 只反映
 * 速度环 PID 输出 (即摩擦力矩估计)。模块不触碰底盘平衡控制, 互斥由调用方保证。
 */
#ifndef WHEEL_IDENT_H
#define WHEEL_IDENT_H

#include "dji_motor.h"

/* 辨识模式 */
typedef enum
{
    WHEEL_IDENT_IDLE = 0,
    WHEEL_IDENT_STRIBECK,   /* 速度环扫点 -> 摩擦模型 */
    WHEEL_IDENT_SPEED_STEP  /* 速度阶跃 -> 速度环 PID */
} WheelIdentMode_e;

typedef struct
{
    DJIMotorInstance *wheel[2]; /* [0]=左 [1]=右 */

    WheelIdentMode_e mode;
    uint8_t side;    /* 0=左, 1=右, 2=双 */
    uint8_t running;

    /* 激励状态 */
    uint16_t point_idx;  /* 当前扫点序号 */
    uint32_t hold_tick;  /* 当前点已保持拍数 */
    uint32_t step_phase; /* 阶跃相位 */
    float v_ref;         /* 当前速度参考 (输出轴 rad/s) */

    /* 进入辨识前的摩擦前馈开关, 退出时恢复 */
    uint8_t ff_enable_saved[2];

    /* 进入辨识前的速度环输出限幅, 退出时恢复 (辨识期间钳到 ±3 N·m) */
    float sp_max_out[2];
    float sp_max_out_neg[2];
    float sp_i_limit[2];
} WheelIdent_t;

/* 全局实例: motor_task (1kHz) 负责推进, chassis 负责命令/状态查询 */
extern WheelIdent_t g_wheel_ident;

/* 绑定电机指针, 不启动辨识 */
void WheelIdent_Init(WheelIdent_t *wi, DJIMotorInstance *wheel0,
                     DJIMotorInstance *wheel1);

/* 摩擦辨识: 速度环扫点 */
void WheelIdent_StartStribeck(WheelIdent_t *wi, uint8_t side);

/* 速度环辨识: 方波阶跃, amplitude 为阶跃幅值 (rad/s) */
void WheelIdent_StartSpeedStep(WheelIdent_t *wi, uint8_t side, float amplitude);

void WheelIdent_Stop(WheelIdent_t *wi);

/* 1kHz 推进: 计算参考、下发电机、RTT 输出。返回 1 表示本拍占用了轮子输出。 */
int WheelIdent_Tick(WheelIdent_t *wi, uint32_t tick);

/* 是否正在辨识 (供调用方判断互斥) */
static inline uint8_t WheelIdent_IsRunning(const WheelIdent_t *wi)
{
    return (wi != 0) ? wi->running : 0U;
}

/* ---- RAM 采集缓冲 (不依赖 RTT/GDB server) ----
 * 100 Hz 记录 15 s, 每样本 7 个 int16:
 *   vref/vL/vR x1000 (rad/s), tauL/tauR x10000 (N·m), curL/curR x100 (A)
 * JLink savebin 从 wi_buf 导出, wi_buf_n 为已写样本数。 */
#define WI_BUF_N 1500
extern volatile uint32_t wi_buf_n;

#endif /* WHEEL_IDENT_H */
