/**
 * @file chassis.c
 * @brief 底盘 1 kHz 调度壳
 *
 * 1 kHz: 传感器快照 -> 估计层 -> 状态机
 * 200 Hz: 检测层 (触地/异常/台阶/起跳窗/过坎)
 *
 * 控制层(reference / balance_control / output_map)尚未接入, 当前电机保持
 * 停止/失能; 接入后把 MotorSafeHold() 替换为实际力矩输出。
 */
#include "chassis.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "mtf01.h"
#include "message_center.h"
#include "power_switch.h"
#include "referee_task.h"
#include "ins_task.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"
#include "buzzer.h"
#include "CAN_supercap_communication.h"
#include "chassis_power_control.h"

#include "sensor_snapshot.h"
#include "wheel_odometry.h"
#include "chassis_estimator.h"
#include "contact_detect.h"
#include "fault_detect.h"
#include "step_detect.h"
#include "jump_window.h"
#include "cross_bank.h"
#include "fsm_core.h"
#include "balance_control.h"
#include "leg_length_ctrl.h"
#include "standup_handover.h"
#include "leg_kinematics.h"
#include "leg_geometry.h"
#include "output_map.h"
#include "model_generated.h"
#include <math.h>
#include <string.h>

#define DEG2RAD 0.017453292519943295f
#define DETECT_PERIOD 5U /* 1 kHz / 5 = 200 Hz */

/* 控制层总开关: 0=只跑台架调试, 1=进 MATURE 自动平衡 */
#ifndef CHASSIS_CONTROL_ENABLE
#define CHASSIS_CONTROL_ENABLE 1
#endif
/* LQR 开关: 0 = 只做腿长 200mm + 摆角 0° 保持(调试), 1 = 完成后交给 LQR */
#ifndef CHASSIS_LQR_ENABLE
#define CHASSIS_LQR_ENABLE 1
#endif
/* PDF 11 DrawBack: lmin = 0.10 m, 退出条件 |l - lmin| < 0.05 m。
 * 注意: 本车运动学/动力学辨识范围是 0.125~0.330 m, 0.10 m 已在模型有效
 * 范围之外, 因此"收腿目标"取模型下限 0.125 m; 但退出判据仍按 PDF 用
 * lmin=0.10 (即腿长 < 0.15 m 即满足), 两者不混用。 */
#ifndef LEG_LMIN_PDF
#define LEG_LMIN_PDF 0.100f   /* PDF 的 lmin, 仅用于退出判据 */
#endif
#ifndef LEG_DRAW_MIN
#define LEG_DRAW_MIN 0.125f   /* 实际收腿目标: 模型有效下限 */
#endif
/* 站稳后抬升到的正常工作腿长 (K 表 150~300mm 区间内, 取中间偏下最稳) */
#ifndef LEG_NOMINAL
#define LEG_NOMINAL 0.185f   /* 平衡腿长: 重心更低, 减小晃动 */
#endif
/* 稳定后伸腿速率 (m/s) */
#ifndef LEG_RAISE_RATE
#define LEG_RAISE_RATE STANDUP_HANDOVER_RISE_MPS
#endif
/* 起身阶段重力前馈主开关。抬升/保持阶段必须托住车重 (每腿 ~79N):
 * 前馈关掉时, 位置环 + 助力在 ~60N/腿 就顶不动车 (整车 158N/2 腿),
 * 实测卡在 150mm。phase 0 (摆正) 的前馈仍由阶段逻辑单独置 0。
 * 悬挂空载试验时改为 0 编译。 */
#ifndef STANDUP_GRAVITY_FF_SCALE
#define STANDUP_GRAVITY_FF_SCALE 1.0f
#endif
/* 保持阶段轮子跟随 pitch 的小增益 (N·m/rad): 跟着车体俯仰轻轻带轮子,
 * 把 pitch 带到一个合适的交接姿态。增益很小, 限幅 ±2。 */
#ifndef STANDUP_HANDOVER_PITCH_GAIN
#define STANDUP_HANDOVER_PITCH_GAIN 5.0f
#endif
/* 起身抬升阶段的目标竖直高度 h = l·cosθ (m)。
 * 关键: 车体搁在 20cm 台架上, 实测腿长 178mm 时髋高 251mm 才高于台架。
 * 目标 170mm 时腿已经伸到头、车体却还贴在台架上 (用户实测), 所以必须
 * 抬到 h≈185mm (腿长 ≈186mm) 才能真正离架; 离架后由 LQR 接管平衡
 * (见下面轮子俯仰环的注释)。 */
#ifndef STANDUP_H_TARGET
#define STANDUP_H_TARGET STANDUP_HANDOVER_HEIGHT_M
#endif
/* 台架分步测试: 1=只做"摆腿到 0°"(保持入口高度、轮子不出力、不伸腿),
 * 0=完整起身。调通摆角后再切回 0 测伸腿。 */
#ifndef STANDUP_SWING_ONLY
#define STANDUP_SWING_ONLY 0   /* 0=完整起身(摆腿->伸腿->LQR), 调通交接用 */
#endif
/* 交接门限/承重判据统一在 standup_handover.h/.c；178mm 只是最短接管腿长。 */
/* 轮子平衡通道的放行高度: 竖直投影 h=l·cosθ 超过台架卡点(~0.18m)后,
 * 轮子才真正承重。低于它时轮子悬空/压在台架上, 给力矩只会空转或把车从
 * 台架上滚出去。所有起身阶段(0/1/2)统一用这一个门限。 */
#ifndef STANDUP_WHEEL_RELEASE_H
#define STANDUP_WHEEL_RELEASE_H 0.178f
#endif
/* 摆正/抬升阶段轮子"跟随"增益: 对轮心相对机体的水平速度做一个软速度环,
 * 让轮子跟着腿的摆动/伸缩滚。腿是闭链机构, 摆角变化必然要求轮心水平移动;
 * 轮子被台架摩擦卡住时, 摆矩只能压进腿长方向 (折叠位耦合极强), 腿长被
 * 泵开 -> 摆角过死点。给轮子一个只够克服自身阻力的跟随力矩, 让机构不被
 * 轮子"锁死", 但不去推车 (±1N·m ≈ 13N, 不足以克服车体静摩擦)。 */
#ifndef STANDUP_WHEEL_FOLLOW_K
#define STANDUP_WHEEL_FOLLOW_K 40.0f   /* N per (m/s) */
#endif
#ifndef STANDUP_WHEEL_FOLLOW_MAX
#define STANDUP_WHEEL_FOLLOW_MAX 1.0f  /* N·m */
#endif
/* 起身阶段轮子姿态 PD 增益 (伸腿时): τ_att = -(Kp·θ_b + Kd·θ̇_b)。
 * +轮矩→抬头, 所以抬头要负轮矩。Kp/Kd 直接可整定, 不乘辨识 K
 * (K 是自由倒立摆辨识的, 台架上不适用)。 */
#ifndef STANDUP_ATT_KP
#define STANDUP_ATT_KP 14.0f  /* N·m/rad: 与 LQR 轮行俯仰增益 (~13.8) 同量级 */
#endif
#ifndef STANDUP_ATT_KD
#define STANDUP_ATT_KD 1.5f   /* N·m/(rad/s) */
#endif
/* 起身阶段轮矩限幅: 1/2 N·m 实测接不住离架后的前倾。轮子承重后
 * (h > STANDUP_WHEEL_RELEASE_H) 放到 3 N·m, 与 LQR 轮矩钳位一致;
 * 未承重时仍只给 STANDUP_WHEEL_FOLLOW_MAX, 避免把车从台架上滚出去。 */
#ifndef STANDUP_WHEEL_TQ_LIMIT
#define STANDUP_WHEEL_TQ_LIMIT 3.0f
#endif
/* 未承重 (h < 离架高度) 时的轮矩上限: 上一版±2 N·m 实测能顺利伸腿到
 * 185mm; 收到 ±1 后腿长卡在 150~170mm 的粘滑极限环 (力 0↔190N),
 * 轮子阻力把伸腿运动挡住了。恢复 ±2, 承重后才放到 ±3。 */
#ifndef STANDUP_WHEEL_TQ_LIMIT_UNLOADED
#define STANDUP_WHEEL_TQ_LIMIT_UNLOADED 2.0f
#endif
/* 起身阶段偏航角速度阻尼. LQR 之前没有偏航反馈, 左右腿粘滑/力不对称
 * 会通过差动轮矩把车转走 (实测 φ 漂到 17°). 符号与 LQR K[0][3] 一致:
 * φ̇>0 (左转) -> 左轮 +、右轮 -. */
#ifndef STANDUP_YAW_KD
#define STANDUP_YAW_KD 0.8f    /* N·m/(rad/s) */
#endif
#ifndef STANDUP_YAW_MAX
#define STANDUP_YAW_MAX 0.5f   /* N·m */
#endif
/* 起身阶段不做速度刹车: 实测刹车轮矩会明显干扰起身的俯仰/腿摆平衡，
 * 残速交给交接后的 LQR 处理 (速度误差钳位 + 位置保持)。 */
/* 起身过程水平速度硬门限 (m/s): 超过即全车失能 (锁存)。
 * 起身时车体几乎不动, 正常残速 <0.1m/s; 实测后滑 0.25m/s 已属异常。
 * 留一点余量取 0.35, 真正的打滑/失控会很快穿过它。 */
#ifndef STANDUP_SPEED_STOP
#define STANDUP_SPEED_STOP 0.70f
#endif
/* 轮速绝对兜底: 即使车体速度估计没跟上, 轮子空转到这个速度也必须停 */
#ifndef STANDUP_SPEED_WHEEL_STOP
#define STANDUP_SPEED_WHEEL_STOP 1.20f
#endif
/* 起身/LQR 阶段速度硬停总开关: 0 = 放开 (台架调试 LQR 时不要拦车) */
#ifndef STANDUP_SPEED_GUARD
#define STANDUP_SPEED_GUARD 0
#endif
/* 起身总超时: 腿实际伸展远慢于 30mm/s 参考 (实测 ~4mm/s),
 * 145->190mm 就要 ~12s, 原 15s 不够 -> 超时失能。放到 30s。 */
#ifndef STANDUP_TIMEOUT_MS
#define STANDUP_TIMEOUT_MS 30000U
#endif
/* 起身 roll 差动补偿 (差动腿长, m): 0.8 m/rad -> 每度 roll 约 14mm;
 * 阻尼 0.06; 限幅 ±50mm。原 0.40/±35mm 实测起身时左右晃。 */
#ifndef STANDUP_ROLL_KP
#define STANDUP_ROLL_KP 0.40f
#endif
#ifndef STANDUP_ROLL_KD
#define STANDUP_ROLL_KD 0.03f
#endif
#ifndef STANDUP_ROLL_MAX
#define STANDUP_ROLL_MAX 0.035f
#endif

/* MATURE/LQR 滚转环 (论文 13.14): 独立 PID 作用于 tan(γ), 输出左右腿长差
 * ∆hroll = clamp(PID(0 - tanγ), ±0.12m)。kp=0.5, ki=2e-4, kd=2.0(论文,
 * 未乘周期); 本工程 PID 乘 dt, kd 按周期重取 0.03(与起身一致)。积分项
 * 去掉稳态 roll 偏置, 但 ki 取小避免与 LQR/腿长环打架。 */
#ifndef MATURE_ROLL_KP
#define MATURE_ROLL_KP 0.5f
#endif
#ifndef MATURE_ROLL_KI
#define MATURE_ROLL_KI 0.1f
#endif
#ifndef MATURE_ROLL_KD
#define MATURE_ROLL_KD 0.03f
#endif
#ifndef MATURE_ROLL_MAX
#define MATURE_ROLL_MAX 0.12f   /* 论文限幅 ±0.12 m */
#endif
static float mature_roll_integral;

/* 起身伸腿开关: 1=走仿真验证过的起身流程 (能量整形摆正 -> 稳定保持 -> 以
 *   LEG_RAISE_RATE 伸到 LEG_NOMINAL 并交给 LQR);
 * 0=台架调试模式, 跳过摆正/伸腿, 直接在当前腿长上跑 LQR(腿长环只保持)。
 * 注意: 0 模式在短腿区(<=151mm)是已知退化区, 实测会激励腿摆振荡, 只用于
 * 静态调试, 不要在车体被架子托住时用 0 模式做平衡测试。 */
#ifndef CHASSIS_STANDUP_EXTEND
#define CHASSIS_STANDUP_EXTEND 1
#endif

/* 重心前偏补偿量 (m): 按 MJCF 实际质心 (相对轮轴 +1.6mm, 基本居中)。
 * 摆角参考 θ_ref = -Δx/l, 与腿长反比, 在平衡阶段实时计算。 */
#ifndef CHASSIS_COM_FWD_BIAS
#define CHASSIS_COM_FWD_BIAS 0.0016f
#endif

typedef struct
{
    /* 电机 */
    DJIMotorInstance *wheel_motors[HUBS_NUMBER]; /* 0-左, 1-右 */
    DMMotorInstance *leg_motors[4];              /* ID1..ID4 */

    /* 命令与反馈 */
    Chassis_Ctrl_Cmd_s cmd;
    Chassis_Power_Data_s power_cmd;
    Chassis_Upload_Data_s feedback;
    Gimbal_Upload_Data_s gimbal_feedback;
    chassis_mode_leg leg_mode;
    chassis_peek_mode peek_mode;
    uint8_t supercap_enable;
    uint8_t switch_enable;
    uint8_t feedback_time;
    float hang_height;

    attitude_t *imu_data;
    referee_info_t *referee;
    Referee_Interactive_info_t ui_data;
    SuperCap_s *supercap;
    BuzzzerInstance *buzzer;

#ifdef CHASSIS_BOARD
    Subscriber_t *sub_cmd;
    Subscriber_t *sub_power;
    Publisher_t *pub;
    MTF01_Recv_s *mtf01;
    CANCommInstance *can_comm[4];
    Chassis_Ctrl_Cmd_1s cmd_1;
    Chassis_Ctrl_Cmd_2s cmd_2;
    Chassis_Ctrl_Cmd_3s cmd_3;
    Chassis_Ctrl_Cmd_4s cmd_4;
#endif
#ifdef ONE_BOARD
    Subscriber_t *sub_cmd;
    Subscriber_t *sub_power;
    Publisher_t *pub;
    Subscriber_t *sub_gimbal;
#endif

    /* 估计/检测/状态机 */
    SensorRaw_t raw;
    ChassisEstimator_t estimator;
    ContactDetect_t contact;
    FaultDetect_t fault;
    StepDetect_t step;
    JumpWindow_t jump;
    CrossBank_t bank;
    FsmCore_t fsm;
    ChassisCtx_t ctx;
    Vision_Recv_s *host_cmd;
    ChassisDetect_t detect;
    BalanceControl_t balance;
    LegLengthCtrl_t leg_ctrl;
    ChassisVirtualInput_t virtual_input;
    uint8_t control_ready;
} Chassis_t;

static Chassis_t chassis;
/* 安全硬停锁存: 起身超速/超时后置位, 强制 estop(全车失能),
 * 只能由操作手重新 B,1 (arm 上升沿) 解除。 */
static uint8_t chassis_hard_stop;
/* 起身速度保护的观测量 (Ozone/J-Link 可读): 触发现场冻结在 DEAD */
volatile float chassis_dbg_v_ground;
volatile float chassis_dbg_v_body;
volatile float chassis_dbg_w_l;
volatile float chassis_dbg_w_r;
/* 起身期间记录两腿中的最大腿长 (峰值保持), 用于判断伸腿实际到了多高 */
volatile float chassis_dbg_len_max;
/* 驻车保持 (MATURE 且未 arm): 串联腿在零力矩下会被自重慢慢撑开, 实测
 * 待机几十秒左腿从 148mm/−5° 滑到 366mm/−35°, 翻过死点后故障锁 DEAD。
 * 这里以进入时的实测腿长/摆角为目标做轻力保持, 腿不会自己塌, 也不会
 * "上电自己动"(目标就是当前位姿)。 */
static uint8_t park_hold_init;
static float park_hold_len[CHASSIS_LEG_NUM];
static float park_hold_swing[CHASSIS_LEG_NUM];
/* 操作手手动摆腿让位计数: 误差持续超过阈值 0.2s 就把目标重新锁存到当前
 * 位姿, 避免驻车保持把腿"焊死" (人手能推, 自重慢漂不会误触发)。 */
static uint16_t park_push_cnt;
/* 是否收到过底盘命令: 没有云台板/下位机时消息中心一直是 0, 不能当成 ZERO_FORCE */
static uint32_t chassis_cmd_last_ms;

/* 平衡位置参考: 进入 LQR 时锁存, 防止车慢慢漂走 (s 增益只在锁存后才有意义) */
static float bal_s_ref;
static uint8_t bal_s_ref_valid;

/* 台架单电机力矩调试接口 (定义见 chassis.h, 供 USB 命令 / Ozone 使用) */
ChassisBenchCmd_t chassis_bench;
volatile float chassis_gravity_ff_scale = 0.0f;
/* 台架腿长闭环调试接口 */
ChassisLegTestCmd_t chassis_legtest;
/* 台架轮子速度环调试接口 */
ChassisWheelSpeedTest_t chassis_wheelspeed;
/* 台架 LQR 方向测试 */
ChassisLqrTestCmd_t chassis_lqrtest;
/* 台架髋关节(摆角)闭环调试接口 */
ChassisHipTestCmd_t chassis_hiptest;
/* 主控制平衡使能开关 (USB B,1/B,0) */
volatile uint8_t chassis_balance_arm = 0U; /* 默认关闭(台架安全): 上电不自动起身, 发 B,1 使能 */
/* 起身: 摆正、限速抬升；约 178mm 且双腿承重后缓交 LQR，继续升到 h=190mm。 */
static float standup_start_len[CHASSIS_LEG_NUM];
/* 竖直投影高度 h = l*cosθ: 摆正过程中保持 h0 不变, 抬升阶段 h0 -> 200mm */
static float standup_h0[CHASSIS_LEG_NUM];
static float standup_h_ref[CHASSIS_LEG_NUM];
/* 实际下发的腿长参考 (限速后) */
static float standup_len_ref[CHASSIS_LEG_NUM];
/* 重力前馈缩放: 摆正 0 -> 抬升随斜坡到 1 */
static float standup_ff_scale;
static uint32_t standup_t0;
static uint8_t standup_active;
static uint8_t standup_phase; /* 0=摆正, 1=抬升/等待承重, 2=LQR 缓交 */
static StandupHandover standup_handover;
static StandupHandoverObservation handover_observation;
/* 交接软接管: 接管后 0.8s 内限制输出变化率 (只限斜率, 不动幅值上限),
 * 避免 LQR 一拍从 +0.7 N·m 砸到 -3 N·m 把腿摆甩出有效域。 */
static float handover_soft_prev[4];
static uint16_t handover_soft_cnt;
static uint8_t handover_soft_init;
/* 交接后姿态稳定计时 (100 拍 = 0.1 s 粒度; 300 拍 = 0.3 s):
 * |θb|<0.05, |θḃ|<0.3, |swing|<0.1, |swing_dot|<0.5 连续满足后才锁存
 * "停止位置" —— 不再等速度先归零 (实测车一直走, 位置环永远不工作)。 */
static uint16_t att_stable_cnt;
static uint16_t standup_stable_cnt; /* 稳定保持拍数 */
static uint8_t standup_swing_ok; /* 抬升阶段摆角是否在限内(超限暂停伸腿) */
/* 突破推力斜坡 (0..1): 折叠段需要 >90N, 越过 148mm 后平滑撤, 交接时直接清零 */
static float standup_break_scale;
/* 突破推力"已破静摩擦"滞环标志: 腿一旦真的动起来就快速撤力, 防止粘滑极限环 */
static uint8_t standup_break_moving;
/* 每腿滤波后的腿长速率 (20ms 一阶低通), 突破推力判断"是否已动"用 */
static float standup_len_rate_f[CHASSIS_LEG_NUM];
/* 大摆角/过死点: 摆角回中模式 (腿长力置 0, 只用摆角 PD 拉回 0°) */
static uint8_t swing_recover;
/* LQR 摆角参考缓交: 从交接瞬间的实测摆角限速挪到辨识配平值, 避免参考跳变 */
/* ---- 交接/平衡录波 (诊断): armed 起 1 kHz 记录 2.4 s, 放 AXI SRAM2 192KB
 * (J-Link 实测 0x24020000~0x2404FFFF 可读写; 固件未开 D-Cache, 读取一致)。
 * DTCM 128KB 空出来不再占用。环形缓冲, 故障时冻结。 ----
 * 通道 (共 20):
 *   0 θb          1 θḃ
 *   2 θL          3 θR
 *   4 lenL        5 lenR
 *   6 FL          7 FR
 *   8 τid1        9 τid2        10 τid3       11 τid4
 *   12 s_dot
 *   13 轮矩L(前进) 14 轮矩R(前进)   ← 电机实际指令 torque_ref×方向, 含摩擦前馈
 *   15 φ̇(偏航率)
 *   16 轮速L(m/s) 17 轮速R(m/s)    ← raw omega×方向×R, 前进为正
 *   18 支撑力L    19 支撑力R       ← estimator.support.force
 * 故障/失能时冻结, 保留故障前最后 2.4 s; 用 JLink savebin 从 dbg_log 导出。 */
#define DBG_LOG_CH 20
#define DBG_LOG_N  2400
static float dbg_log[DBG_LOG_CH][DBG_LOG_N] __attribute__((section(".diag_log")));
static volatile uint32_t dbg_log_n;
static uint8_t dbg_log_started;
/* 故障冻结: 一旦失能/故障/摔倒趋势出现就停止写入, 把故障前最后 2s
 * 留在环形缓冲里, 不会因为读数晚了几秒被后续数据覆盖。重新 arm 时清除。 */
static uint8_t dbg_log_frozen;
static float lqr_swing_slew[CHASSIS_LEG_NUM];
static uint8_t lqr_swing_slew_init;
/* 论文 13.7 Ctrl(5): 俯仰参考从交接瞬间的实测姿态按 3 rad/s 限速回零,
 * 避免 LQR 一接管就吃到一个大俯仰误差、腿矩/轮矩阶跃。 */
static float lqr_pitch_slew;
static uint8_t lqr_pitch_slew_init;
/* 过死点关节空间自动恢复: 过死点后腿长/摆角是外推假值, 只能按关节角
 * 把腿拉回最后一次有效姿态。recover_q 在腿状态有效时持续刷新。 */
static float recover_q[4];
static uint8_t recover_valid;
static uint8_t recover_on;
/* 起身/调试阶段轮子跟随摆角的力矩 (N·m, 正值表示前进方向) */
static float standup_wheel_tq;
/* 进 MATURE 后的起飞宽限截止时刻: 期间忽略 need_flight */
static uint32_t flight_grace_until;
/* 髋关节台架: 触发时锁存的腿长参考 + 两个摆角 PID */
static float hiptest_len_ref[CHASSIS_LEG_NUM] = {0.330f, 0.330f};
static float hiptest_m_theta[CHASSIS_LEG_NUM];
static PIDInstance hiptest_pid[CHASSIS_LEG_NUM];
/* 起身阶段的摆角环: 负载是整个车体(惯性/支架摩擦), 增益比台架单腿大 */
static PIDInstance standup_pid[CHASSIS_LEG_NUM];
static uint8_t hiptest_pid_ready;
/* 轮速峰峰值统计 (1kHz 采样, 100ms 窗口) */
static float wheel_spd_min[2] = {1.0e9f, 1.0e9f};
static float wheel_spd_max[2] = {-1.0e9f, -1.0e9f};
static float wheel_ripple[2];

static void ChassisWheelMotorsInit(void);
static void ChassisLegMotorsInit(void);
static void ChassisSuperCapInit(void);
static void ChassisCommInit(void);
static void MergeChassisCommands(void);
static void UpdateUIData(void);
static void MotorSafeHold(void);

void ChassisInit(void)
{
#ifdef CHASSIS_BOARD
    chassis.imu_data = INS_Init();
    chassis.mtf01 = MTF01Init(&huart10, NULL);
    /* TODO: power_switch_init 需要 USARTInstance*, 当前工程传入的是 UART 句柄, 先注释 */
    /* power_switch_init(&huart3, NULL); */
    chassis.host_cmd = VisionInit(NULL, NULL); /* USB VCP 调试/控制 */
#endif

    ChassisWheelMotorsInit();
    ChassisLegMotorsInit();
    ChassisSuperCapInit();
    ChassisCommInit();

#ifdef CHASSIS_BOARD
    USART_H7_SetBaudRateOnly(&huart1, 115200);
    chassis.referee = UITaskInit(&huart1, &chassis.ui_data);
#endif

    {
        Buzzer_config_s buzzer_cfg = {
            .alarm_level = ALARM_LEVEL_HIGH,
            .loudness = 0,
            .octave = OCTAVE_2,
        };
        chassis.buzzer = BuzzerRegister(&buzzer_cfg);
    }

    /* 控制层未接入: 轮子先停, 关节保持失能 */
    MotorSafeHold();

    /* 估计/检测/状态机初始化 */
    {
        SensorSnapshotConfig_t scfg;
        int i;
        for (i = 0; i < 4; i++)
            scfg.leg_motors[i] = chassis.leg_motors[i];
        scfg.wheel_motors[0] = chassis.wheel_motors[0];
        scfg.wheel_motors[1] = chassis.wheel_motors[1];
        SensorSnapshot_Init(&scfg);
    }
    ChassisEstimator_Init(&chassis.estimator);
    ContactDetect_Init(&chassis.contact);
    FaultDetect_Init(&chassis.fault);
    StepDetect_Init(&chassis.step);
    JumpWindow_Init(&chassis.jump);
    CrossBank_Init(&chassis.bank);
    FsmCore_Init(&chassis.fsm);

    memset(&chassis.ctx, 0, sizeof(chassis.ctx));
    memset(&chassis.detect, 0, sizeof(chassis.detect));
    chassis.ctx.mode = CHASSIS_MODE_DEAD;
    BalanceControl_Init(&chassis.balance);
    LegLengthCtrl_Init(&chassis.leg_ctrl);
    OutputMap_Init();
    chassis.control_ready = CHASSIS_CONTROL_ENABLE;
}

/* 轮毂电机初始化: 2 个 M3508 (C620), 挂 CAN3 */
static void ChassisWheelMotorsInit(void)
{
    Motor_Init_Config_s cfg = {
        .can_init_config.can_handle = &hcan3,
        .controller_param_init_config = {
            /* 参数来自 ZZU 板端轮毂辨识 rt-wheel-pid-final-20261129:
             * 速度环 Kp=20 Ki=50(右)/100(左) Kd=0.2@10ms -> 0.02@1ms;
             * 我们速度环跑 1kHz (报告 6.2 建议提高速度环改善低速粘滑);
             * 力矩(电流)环 1kHz, Kp=1.0 Ki=200, 积分限幅 = 6 N·m. */
            .speed_PID = { .Kp = 2.5f, .Ki = 25.0f, .Kd = 0.0f, .IntegralLimit = 6.0f, .DeadBand = 0.0f,
                           .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                           .MaxOut = DJI_M3508_NEW_MAX_TORQUE_NM, .MaxOut_ = -DJI_M3508_NEW_MAX_TORQUE_NM },
            .current_PID = { .Kp = 1.0f, .Ki = 200.0f, .Kd = 0.0f, .IntegralLimit = 6.0f,
                             .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                             .MaxOut = DJI_M3508_NEW_MAX_TORQUE_NM, .MaxOut_ = -DJI_M3508_NEW_MAX_TORQUE_NM }
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508,
    };
    uint32_t tx_ids[HUBS_NUMBER] = {2, 1}; /* 0=左轮=C620 ID2, 1=右轮=C620 ID1 */

    for (int i = 0; i < HUBS_NUMBER; i++)
    {
        cfg.can_init_config.tx_id = tx_ids[i];
        chassis.wheel_motors[i] = DJIMotorInit(&cfg);
        if (chassis.wheel_motors[i])
        {
            DJIMotorSetGearbox(chassis.wheel_motors[i], DJI_GEARBOX_NEW);
            /* 左轮反向静摩擦大, 速度积分需要更大 (辨识结论: Ki=100) */
            chassis.wheel_motors[i]->motor_controller.speed_PID.Ki =
                (i == 0) ? 60.0f : 40.0f;
            {
                /* Stribeck 摩擦前馈, 参数来自 ZZU 轮毂辨识 (方向已映射到本车):
                 * 左轮: 本车 +速度 = 辨识里的反方向;
                 * 右轮: 本车 +速度 = 辨识里的正方向。
                 * Fs 取实测挣脱力矩 ~0.5 N·m (转子的齿槽力矩与位置有关)。 */
                DJI_FrictionFF_s ff;
                if (i == 0)
                {
                    ff.c_pos = 0.474f; ff.fs_pos = 0.55f; ff.ws_pos = 6.44f; ff.b_pos = 0.0f;
                    ff.c_neg = 0.382f; ff.fs_neg = 0.50f; ff.ws_neg = 6.46f; ff.b_neg = 0.0215f;
                }
                else
                {
                    ff.c_pos = 0.248f; ff.fs_pos = 0.40f; ff.ws_pos = 6.0f;  ff.b_pos = 0.0f;
                    ff.c_neg = 0.424f; ff.fs_neg = 0.55f; ff.ws_neg = 6.0f;  ff.b_neg = 0.0f;
                }
                DJIMotorSetFrictionFF(chassis.wheel_motors[i], &ff);
            }
        }
    }
}

/* 腿关节: 4 个 DM, 挂 CAN1 */
static void ChassisLegMotorsInit(void)
{
    static const uint8_t can_ids[4] = {5, 6, 7, 8};
    static const uint8_t fb_ids[4] = {21, 22, 23, 24};
    static const DM_Motor_Limit_s dm_limits[4] = {
        {3.14159f, 45.0f, 54.0f},
        {3.14159f, 45.0f, 54.0f},
        {12.5f, 45.0f, 54.0f},
        {12.5f, 45.0f, 54.0f},
    };
    const DMMotor_Torque_Config_s torque_cfg = {
        .torque_limit = 40.0f,
        .stopped_speed = 0.05f,
    };
    Motor_Init_Config_s cfg = {
        .can_init_config.can_handle = &hcan1,
        .controller_setting_init_config = {
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
    };

    for (int i = 0; i < 4; i++)
    {
        cfg.can_init_config.tx_id = can_ids[i];
        cfg.can_init_config.rx_id = fb_ids[i];
        chassis.leg_motors[i] = DMMotorInit(&cfg);
        if (chassis.leg_motors[i] == NULL)
            continue;
        DMMotorSetDMType(chassis.leg_motors[i], DM8009);
        DMMotorSetLimits(chassis.leg_motors[i], &dm_limits[i]);
        DMMotorSetTorqueConfig(chassis.leg_motors[i], &torque_cfg);
        DMMotorSetControlMode(chassis.leg_motors[i], DM_CTRL_MIT);
        /* 上电即使能, 零力矩保持(不发位置目标, 不抱轴)。紧急模式(DEAD/estop)
         * 由 MotorSafeHold 进一步失能。 */
        DMMotorSetRef(chassis.leg_motors[i], 0.0f);
        DMMotorEnable(chassis.leg_motors[i]);
    }
}

static void ChassisSuperCapInit(void)
{
    chassis.supercap = SuperCapInit(&hcan3);
    if (chassis.supercap)
    {
        chassis.supercap->TX_Temp.power_target_w = 45;
        chassis.supercap->TX_Temp.referee_power_w = 0;
    }
}

static void ChassisCommInit(void)
{
#ifdef CHASSIS_BOARD
    CANComm_Init_Config_s comm_conf1 = {
        .can_config = { .can_handle = &hcan2, .tx_id = 0x311, .rx_id = 0x312 },
        .target_struct_len = sizeof(Chassis_Ctrl_Cmd_1s)
    };
    chassis.can_comm[0] = CANCommInit(&comm_conf1);

    CANComm_Init_Config_s comm_conf2 = {
        .can_config = { .can_handle = &hcan2, .tx_id = 0x315, .rx_id = 0x313 },
        .target_struct_len = sizeof(Chassis_Ctrl_Cmd_2s)
    };
    chassis.can_comm[1] = CANCommInit(&comm_conf2);

    CANComm_Init_Config_s comm_conf3 = {
        .can_config = { .can_handle = &hcan2, .tx_id = 0x316, .rx_id = 0x314 },
        .target_struct_len = sizeof(Chassis_Ctrl_Cmd_3s)
    };
    chassis.can_comm[2] = CANCommInit(&comm_conf3);

    CANComm_Init_Config_s comm_conf4 = {
        .can_config = { .can_handle = &hcan2, .tx_id = 0x319, .rx_id = 0x317 },
        .target_struct_len = sizeof(Chassis_Ctrl_Cmd_4s)
    };
    chassis.can_comm[3] = CANCommInit(&comm_conf4);

    chassis.sub_cmd = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis.sub_power = SubRegister("power_cmd", sizeof(Chassis_Power_Data_s));
    chassis.pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif
#ifdef ONE_BOARD
    chassis.sub_cmd = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis.sub_power = SubRegister("power_cmd", sizeof(Chassis_Power_Data_s));
    chassis.pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
    chassis.sub_gimbal = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
#endif
}

static void MergeChassisCommands(void)
{
#ifdef CHASSIS_BOARD
    if (CANCommGet(chassis.can_comm[0], CAN_DATA_MIXED, &chassis.cmd_1))
    {
        chassis.cmd.vx = -chassis.cmd_1.vx;
        chassis.cmd.vy = -chassis.cmd_1.vy;
    }
    if (CANCommGet(chassis.can_comm[1], CAN_DATA_MIXED, &chassis.cmd_2))
    {
        chassis.cmd.wz = chassis.cmd_2.wz;
        chassis.cmd.offset_angle = chassis.cmd_2.offset_angle;
    }
    if (CANCommGet(chassis.can_comm[2], CAN_DATA_MIXED, &chassis.cmd_3))
    {
        chassis_cmd_last_ms = HAL_GetTick();
        chassis.cmd.chassis_mode = chassis.cmd_3.chassis_mode;
        chassis.supercap_enable = chassis.cmd_3.supercap_enable;
        chassis.peek_mode = chassis.cmd_3.peek_mode;
    }
    if (CANCommGet(chassis.can_comm[3], CAN_DATA_MIXED, &chassis.cmd_4))
    {
        chassis.switch_enable = chassis.cmd_4.leg_switch;
        chassis.leg_mode = chassis.cmd_4.chassis_mode_leg;
        chassis.hang_height = chassis.cmd_4.hang_height;
    }
#endif
}

static void MotorSafeHold(void)
{
    int i;
    /* 不论 DEAD / estop / 未 arm, DM 一律保持"使能 + 零力矩"(自由态):
     * 失能(0xFD)会让 DM 停止回帧, 每次关节重新上电都得再清错/握手才能恢复,
     * 表现就是"关节没反馈、腿摆不动"。零力矩使能既保证用手能摆腿, 又保持反馈,
     * 重新上电也会自动进入这个自由态。轮子照常零电流。 */
    for (i = 0; i < HUBS_NUMBER; i++)
        if (chassis.wheel_motors[i])
            DJIMotorStop(chassis.wheel_motors[i]);
    for (i = 0; i < 4; i++)
        if (chassis.leg_motors[i])
        {
            DMMotorSetRef(chassis.leg_motors[i], 0.0f);
            DMMotorEnable(chassis.leg_motors[i]);
        }
}
static void FillContextSensor(void)
{
    int i;
    const JointState_t *j = &chassis.estimator.joints;

    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        chassis.ctx.sensor.leg_len[i] = j->leg[i].length;
        chassis.ctx.sensor.leg_swing[i] = j->leg[i].swing;
        chassis.ctx.sensor.leg_len_dot[i] = j->leg[i].length_dot;
        chassis.ctx.sensor.leg_swing_dot[i] = j->leg[i].swing_dot;
        chassis.ctx.sensor.joint_torque[i][0] = j->leg[i].tau_front;
        chassis.ctx.sensor.joint_torque[i][1] = j->leg[i].tau_rear;
    }
    for (i = 0; i < CHASSIS_WHEEL_NUM; i++)
    {
        chassis.ctx.sensor.wheel_speed[i] = chassis.estimator.odom.forward;
        chassis.ctx.sensor.wheel_current[i] = chassis.raw.wheel_current[i];
    }
    chassis.ctx.sensor.roll = chassis.raw.imu.roll;
    chassis.ctx.sensor.pitch = chassis.raw.imu.pitch;
    chassis.ctx.sensor.yaw = chassis.raw.imu.yaw;
    for (i = 0; i < 3; i++)
    {
        chassis.ctx.sensor.gyro[i] = chassis.raw.imu.gyro[i];
        chassis.ctx.sensor.accel[i] = chassis.raw.imu.accel_b[i];
    }
    chassis.ctx.sensor.imu_valid = chassis.raw.imu.valid;
    chassis.ctx.sensor.bus_voltage = chassis.raw.bus_voltage;
    chassis.ctx.sensor.supercap_energy_pct = chassis.raw.supercap_energy_pct;
    chassis.ctx.sensor.supercap_ready = chassis.raw.supercap_ready;
}

static void UpdateUIData(void)
{
#ifdef CHASSIS_BOARD
    if (chassis.supercap)
    {
        chassis.ui_data.super_cap.buffer_energy =
            (float)chassis.supercap->CAN_SuperCapRXData.SuperCapEnergy;
        chassis.ui_data.super_cap.SuperCapReady =
            (chassis.supercap->CAN_SuperCapRXData.SuperCapReady == READY) ? 1 : 0;
    }
    chassis.ui_data.friction_mode = chassis.cmd_4.chassis_mode_leg;
    chassis.ui_data.height = chassis.cmd_4.hang_height;
    chassis.ui_data.switch_flag = chassis.cmd_4.leg_switch;
    chassis.ui_data.enable_super_cap = chassis.cmd_3.supercap_enable;
    chassis.ui_data.peek_mode = chassis.cmd_3.peek_mode;
    chassis.ui_data.super_cap.chassis_power_mx = chassis.power_cmd.chassis_power_mx;
    chassis.ui_data.Chassis_Power_Data.chassis_power_mx = chassis.power_cmd.chassis_power_mx;
    chassis.ui_data.reverse_flag = chassis.cmd_4.reverse_flag;
    for (uint8_t i = 0; i < 4; i++)
        chassis.ui_data.leg_motor.motor[i] =
            chassis.leg_motors[i] ? chassis.leg_motors[i]->measure.T_Mos : 0.0f;
#endif
}

void ChassisGetHostFeedback(Chassis_Host_Feedback_s *out)
{
    int i;

    if (out == 0)
        return;
    memset(out, 0, sizeof(*out));
    out->now_ms = (uint32_t)DWT_GetTimeline_ms();
    out->mode = (uint8_t)chassis.ctx.mode;
    out->valid = chassis.estimator.valid;
    out->fault = (uint8_t)chassis.detect.fault;
    out->s = chassis.ctx.state.s;
    out->s_dot = chassis.ctx.state.s_dot;
    out->phi = chassis.ctx.state.phi;
    out->phi_dot = chassis.ctx.state.phi_dot;
    /* 显示用 IMU 原始约定(低头为正), 控制状态内部是反向的 */
    out->pitch = chassis.raw.imu.pitch;
    out->pitch_dot = chassis.raw.imu.gyro[1];
    out->roll = chassis.raw.imu.roll;
    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        out->leg_len[i] = chassis.estimator.joints.leg[i].length;
        out->leg_swing[i] = chassis.estimator.joints.leg[i].swing;
        out->leg_len_dot[i] = chassis.estimator.joints.leg[i].length_dot;
        out->leg_swing_dot[i] = chassis.estimator.joints.leg[i].swing_dot;
        out->support[i] = chassis.estimator.support.force[i];
        out->wheel_torque[i] = chassis.virtual_input.wheel_torque[i];
    }
    out->trust = chassis.estimator.trust;
    out->ltr = chassis.estimator.support.ltr;
    out->wheel_speed[0] = chassis.estimator.odom.left;
    out->wheel_speed[1] = chassis.estimator.odom.right;
    for (i = 0; i < CHASSIS_WHEEL_NUM; i++)
    {
        if (chassis.wheel_motors[i] != NULL)
        {
            /* 台架两轮均为新减速箱, 直接常量换算 (避免每拍调用减速比函数) */
            out->wheel_raw_speed[i] =
                chassis.wheel_motors[i]->measure.speed_aps *
                (0.017453292519943295f / DJI_M3508_NEW_RATIO);
        }
        out->wheel_ripple[i] = wheel_ripple[i];
    }
    /* LQR 虚拟输入 [Twl, Twr, Tbl, Tbr] */
    out->lqr_u[0] = chassis.virtual_input.wheel_torque[0];
    out->lqr_u[1] = chassis.virtual_input.wheel_torque[1];
    out->lqr_u[2] = chassis.virtual_input.leg_torque[0];
    out->lqr_u[3] = chassis.virtual_input.leg_torque[1];
}

void ChassisTask(void)
{
    static uint32_t dwt_cnt = 0;
    static uint32_t tick = 0;
    float dt = DWT_GetDeltaT(&dwt_cnt);
    uint8_t healthy;

    if (!isfinite(dt) || dt <= 0.0f || dt > 0.01f)
        dt = 0.001f;

#ifdef ONE_BOARD
    if (SubGetMessage(chassis.sub_cmd, &chassis.cmd))
        chassis_cmd_last_ms = HAL_GetTick();
    SubGetMessage(chassis.sub_power, &chassis.power_cmd);
    SubGetMessage(chassis.sub_gimbal, &chassis.gimbal_feedback);
#endif
#ifdef CHASSIS_BOARD
    if (SubGetMessage(chassis.sub_cmd, &chassis.cmd))
        chassis_cmd_last_ms = HAL_GetTick();
    SubGetMessage(chassis.sub_power, &chassis.power_cmd);
    MergeChassisCommands();
    if (chassis.cmd_3.ui_init_enable == 1)
        MyUIInit();
#endif

#if defined(CHASSIS_BOARD) || defined(ONE_BOARD)
    VisionProcess();
#endif

    {
        static uint8_t last_arm_hs;
        uint8_t estop = (chassis.host_cmd != 0 && chassis.host_cmd->estop) ? 1U : 0U;
        /* 操作手重新发 B,1 (arm 0->1) = 对安全硬停的确认, 解除锁存 */
        if (chassis_balance_arm && !last_arm_hs)
        {
            chassis_hard_stop = 0U;
            dbg_log_started = 0U;
            dbg_log_n = 0U;
            dbg_log_frozen = 0U;
            mature_roll_integral = 0.0f;
        }
        last_arm_hs = chassis_balance_arm;

        /* 指令急停只在指令新鲜时生效 (200ms)。原来 chassis_cmd_received 是
         * 永不清除的锁存位, 收到过一次 ZERO_FORCE (枚举值 0, 也是默认值)
         * 之后 estop 会永久为 1 -> 状态机永远 DEAD, 实车表现为"跑到一半
         * 突然失能/反复恢复"。 */
        if (chassis.cmd.chassis_mode == CHASSIS_ZERO_FORCE &&
            (uint32_t)(HAL_GetTick() - chassis_cmd_last_ms) <= 200U)
            estop = 1U;
        /* 安全硬停锁存 -> 强制急停 (FSM 进 DEAD, MotorSafeHold 失能电机) */
        if (chassis_hard_stop)
            estop = 1U;
        FsmCore_RequestEstop(&chassis.fsm, estop);
    }


    /* 1 kHz: 快照 + 估计 */
    SensorSnapshot_Update(&chassis.raw);
    /* 关节重新上电上线: 立刻进入零力矩 + 使能 (自由态)。
     * DM 重新上电会恢复 flash 里保存的控制模式, 在模式握手完成前可能"上力";
     * 同时把控制模式确认标志清掉, 让驱动重新握手确认是 MIT 之后再发零力矩帧
     * —— 避免旧标志还在, 把 MIT 零帧当成位置指令发出去。 */
    {
        static uint8_t last_leg_on[4];
        static uint8_t last_all_on;
        uint8_t all_on = 1U;
        int k;
        for (k = 0; k < 4; k++)
        {
            uint8_t on = chassis.raw.leg_online[k];
            if (!on)
                all_on = 0U;
            if (on && !last_leg_on[k] && chassis.leg_motors[k] != NULL)
            {
                DMMotorInstance *m = chassis.leg_motors[k];
                uint8_t md[4] = {(uint8_t)DM_CTRL_MIT, 0U, 0U, 0U};
                /* 上线立即强制切 MIT: 直接写寄存器 10 = MIT, 不等驱动慢慢握手。
                 * 之前右腿保持位置模式抱死就是握手没完成造成的。 */
                DMMotorSetControlMode(m, DM_CTRL_MIT);
                DMMotorWriteRegister(m, 10U, md);
                m->control_mode_confirmed = 0U;
                m->reported_control_mode = 0U;
                m->mode_request_sent = 0U;
                DMMotorSetRef(m, 0.0f);
                DMMotorEnable(m);
            }
            last_leg_on[k] = on;
        }
        /* 四关节从离线恢复 (全部上线上升沿): 离线期间编码器全 0, 五连杆
         * 算出 421mm/-74° 假姿态, 每 5ms 让 a1/a2 各加 1, c1/c2 会累计到
         * 几万; 这个计数只能按 200Hz 递减, 上电后要等几分钟才恢复 MATURE
         * (实测 49426 -> 4 分钟). 这里清掉离线期间的假计数; 真实故障会在
         * 恢复后继续累计 (≥0.3s 才判 DANGEROUS), 不会被掩盖。 */
        if (all_on && !last_all_on)
        {
            chassis.fault.c1 = 0.0f;
            chassis.fault.c2 = 0.0f;
            chassis.fault.c_ot = 0.0f;
        }
        last_all_on = all_on;
    }
    {
        /* airborne 只看状态机是否真的在飞行/跳跃。
         * 不能用接触检测的 need_flight: 台架上车体被托住、腿没有支撑力,
         * 会被误判成腾空, 速度 KF 就会退化成纯加速度积分而漂移。 */
        uint8_t airborne = (chassis.ctx.mode == CHASSIS_MODE_FLIGHT ||
                            chassis.ctx.mode == CHASSIS_MODE_JUMP) ? 1U : 0U;
        ChassisEstimator_Update(&chassis.estimator, &chassis.raw,
                                airborne, dt, &chassis.ctx.state);
    }
    /* 腿长环的重力前馈需要腿相对世界系的夹角 = 摆角 + 车体俯仰 */
    chassis.leg_ctrl.body_pitch = chassis.ctx.state.theta_b;
    FillContextSensor();

    /* 大摆角/过死点: 腿需要被摆回 0°。只要任一腿摆角、腿长或**关节角**
     * 越界, 就进入"摆角回中"模式: 腿长力置 0, 只用摆角 PD 把 θ 拉回 0,
     * 腿回到有效区后自动退出。这是实车可达状态的正式处理, 不是临时补丁。
     *
     * 关节角特判: 运动学拟合只在 0.167~0.33m 有效, 对应关节角范围
     *   右腿 q_active[0]∈[5.40,6.10], q_active[1]∈[1.55,2.32]
     *   左腿 q_active[2]∈[-0.95,-0.10], q_active[3]∈[1.55,2.28]
     * 超出余量即进入"失观测/过死点"。拟合模型的 det(J) 在全程非零,
     * 所以不能用雅可比判奇异, 只能用拟合域本身。 */
    {
        int bad = 0;      /* 进入回中的条件: 摆角>11.5° / 腿长越界 / 关节域外 */
        int settled = 1;  /* 退出回中的条件: 两腿都收到 |θ|<2°, 且状态有效 */
        int i;
        for (i = 0; i < CHASSIS_LEG_NUM; i++)
        {
            const LegState_t *lg = &chassis.estimator.joints.leg[i];
            /* 非起身阶段: 只有摆角真的很大 (29°, 差点触发 35° 故障) 才进入
             * "回中"。原来是 0.12rad(6.9°), 结果起身交接瞬间车体带着 ~6~9°
             * 摆角交给 LQR 时, 回中模式立刻抢走输出: 腿长力清零、只留 ±12N·m
             * 摆角 PD, 车直接掉下来砸台架, 摆角回落后又释放、腿再顶起来,
             * 形成 149~190mm 的来回砸。正常平衡时摆角 5~10° 由 LQR 自己纠,
             * 不需要回中; 真正的过死点由关节域/腿长越界判据兜底。 */
            /* 30° (0.5236 rad): 原来 0.50 rad(28.65°) 离 35° 故障窗口
             * 太近, 实车摆角一过 28.6° 就切腿长力; 放到 30° 留 5° 余量,
             * 仍低于 35° 的立即 DEAD。 */
            if (!isfinite(lg->swing) ||
                (!standup_active && fabsf(lg->swing) > 0.523599f))
                bad = 1;
            if (!isfinite(lg->swing) || fabsf(lg->swing) > 0.017f)
                settled = 0;
            if (!isfinite(lg->length) || lg->length < 0.125f || lg->length > 0.325f)
            {
                bad = 1;
                settled = 0;
            }
        }
        /* 关节角拟合域 (右=索引0/1, 左=索引2/3, 余量 0.25rad)。
         * 起身阶段必须整体屏蔽: 起身就是从折叠位(147mm, 拟合域 167mm 以下)
         * 出发的, 关节天然在域外。不屏蔽的话 swing_recover 会在起身一开始
         * 就置位, 把腿长力清零、只打 ±12N·m 摆角 PD, 腿一根都不伸, 关节在
         * 死点附近高频抖动 (实测 147mm 原地嗡嗡响, 随后翻过死点)。
         * 起身阶段的过死点保护由 OutputMap_Apply 的关节突变特判负责。 */
        if (!standup_active)
        {
            const float *q = chassis.estimator.joints.q_active;
            const float m = 0.25f;
            if (!isfinite(q[0]) || q[0] < 5.40f - m || q[0] > 6.10f + m ||
                !isfinite(q[1]) || q[1] < 1.55f - m || q[1] > 2.32f + m ||
                !isfinite(q[2]) || q[2] < -0.95f - m || q[2] > -0.10f + m ||
                !isfinite(q[3]) || q[3] < 1.55f - m || q[3] > 2.28f + m)
            {
                bad = 1;
                settled = 0;
            }
        }
        if (swing_recover)
        {
            if (settled)
                swing_recover = 0U;
        }
        else if (bad)
        {
            swing_recover = 1U;
        }
    }

    /* 200 Hz: 检测层 */
    if ((tick % DETECT_PERIOD) == 0U)
    {
        const float ddt = 0.005f;
        float h_chassis;
        uint8_t enable_contact = (chassis.ctx.mode == CHASSIS_MODE_MATURE ||
                                  chassis.ctx.mode == CHASSIS_MODE_FLIGHT ||
                                  chassis.ctx.mode == CHASSIS_MODE_JUMP) ? 1U : 0U;
        float l0 = chassis.estimator.joints.leg[0].length;
        float l1 = chassis.estimator.joints.leg[1].length;
        float t0 = chassis.estimator.joints.leg[0].swing;
        float t1 = chassis.estimator.joints.leg[1].swing;

        h_chassis = 0.5f * (l0 * cosf(t0) + l1 * cosf(t1)) + MODEL_R_WHEEL;

        ContactDetect_Update(&chassis.contact, &chassis.estimator.joints,
                             &chassis.estimator.support, enable_contact,
                             (uint8_t)(chassis.ctx.work_mode == CHASSIS_WORK_GYRO),
                             ddt, &chassis.detect);
        FaultDetect_Update(&chassis.fault, &chassis.ctx.state,
                           &chassis.estimator.joints, &chassis.raw.imu,
                           &chassis.virtual_input,
                           (uint8_t)chassis.ctx.mode, ddt, &chassis.detect);
        StepDetect_Update(&chassis.step, &chassis.ctx.state,
                          &chassis.estimator.joints, 0.0f, h_chassis, 0U,
                          (uint8_t)chassis.ctx.mode, ddt, &chassis.detect);
        JumpWindow_Update(&chassis.jump, 0.0f, chassis.ctx.state.s_dot, 0U, 0U,
                          ddt, &chassis.detect);
        CrossBank_Update(&chassis.bank, &chassis.ctx.state,
                         &chassis.estimator.joints, &chassis.estimator.odom,
                         (uint8_t)chassis.ctx.mode, 0U, ddt, &chassis.detect);
    }

    /* 1 kHz: 状态机 */
    {
        /* healthy 消抖: 单拍 IMU/反馈抖动不应反复复位上电计时器 */
        static uint16_t bad_ticks;
        uint8_t h_raw = (chassis.raw.imu.valid &&
                         chassis.raw.leg_online[0] && chassis.raw.leg_online[1] &&
                         chassis.raw.leg_online[2] && chassis.raw.leg_online[3]) ? 1U : 0U;
        if (h_raw)
            bad_ticks = 0U;
        else if (bad_ticks < 1000U)
            bad_ticks++;
        healthy = (bad_ticks < 20U) ? 1U : 0U;
    }

    /* 起身/启动宽限期内忽略接触检测的腾空判断, 让腿长环先把腿加载起来。
     * 注意 standup_active 期间也要一直抑制: 车体压在外界支架上、轮子无负载,
     * 支撑力很低, 接触检测必然误判腾空 (实测会切 FLIGHT -> 超时锁存 DEAD)。 */
    if ((chassis.ctx.mode == CHASSIS_MODE_MATURE &&
         (int32_t)(HAL_GetTick() - flight_grace_until) < 0) ||
        standup_active || chassis_balance_arm)
        chassis.detect.need_flight = 0U;

    FsmCore_Step(&chassis.fsm, &chassis.ctx, &chassis.detect, healthy, dt);
    chassis.ctx.detect = chassis.detect;

    /* 进入 MATURE (上电/关节重新上电后) 启动起身斜坡。
     * 操作手用关节电源当总开关: 断关节电=急停, 重新上电=自动起身。 */
    {
        static ChassisMode_e last_mode;
        static uint8_t last_arm;
        if (chassis.ctx.mode == CHASSIS_MODE_MATURE &&
            (last_mode != CHASSIS_MODE_MATURE ||
             (chassis_balance_arm && !last_arm)))
        {
            int k;
            for (k = 0; k < CHASSIS_LEG_NUM; k++)
            {
                float l = chassis.estimator.joints.leg[k].length;
                float sw = chassis.estimator.joints.leg[k].swing;
                if (!isfinite(l) || l < LEG_KIN_LEN_MIN || l > LEG_KIN_LEN_MAX)
                    l = 0.25f;
                if (!isfinite(sw))
                    sw = 0.0f;
                standup_start_len[k] = l;
                /* 竖直投影高度 h = l*cosθ, 起身过程中保持不变 */
                standup_h0[k] = l * cosf(sw);
                standup_h_ref[k] = standup_h0[k];
                standup_len_ref[k] = l;
                hiptest_m_theta[k] = 0.0f;
                bal_s_ref_valid = 0U;
                PIDReset(&hiptest_pid[k]);
                PIDReset(&standup_pid[k]);
                PIDReset(&chassis.leg_ctrl.pid[k]);
            }
            standup_t0 = HAL_GetTick();
            StandupHandover_Reset(&standup_handover);
            chassis.leg_ctrl.len_rate_f[0] = 0.0f; /* 清掉上一轮的速率, 避免误判"已动" */
            chassis.leg_ctrl.len_rate_f[1] = 0.0f;
#if CHASSIS_STANDUP_EXTEND
            standup_active = 1U;
            standup_phase = 0U; /* 0=摆正, 1=抬升 */
            standup_stable_cnt = 0U;
            standup_swing_ok = 1U;
            standup_ff_scale = 0.0f;
            standup_break_scale = 0.0f;
            standup_break_moving = 0U;
            standup_len_rate_f[0] = 0.0f;
            standup_len_rate_f[1] = 0.0f;
            swing_recover = 0U; /* 起身自己管摆角, 不允许回中模式抢输出 */
            chassis.leg_ctrl.breakaway = 0.0f;
            lqr_swing_slew_init = 0U;
            lqr_pitch_slew_init = 0U;
            chassis_dbg_len_max = 0.0f; /* 本次起身的最大腿长重新记录 */
#else
            /* 台架调试: 不伸腿, 腿长参考锁在当前实测长度, 直接交给 LQR */
            standup_active = 0U;
            standup_phase = 1U;
            standup_ff_scale = 1.0f;
            {
                int kk;
                for (kk = 0; kk < CHASSIS_LEG_NUM; kk++)
                    chassis.ctx.ref.leg_len[kk] = standup_start_len[kk];
            }
#endif
            flight_grace_until = HAL_GetTick() + 10000U;
            /* 起身开始: 蜂鸣器提示 */
            if (chassis.buzzer != NULL)
                AlarmSetStatus(chassis.buzzer, ALARM_ON);
        }
        last_mode = chassis.ctx.mode;
        last_arm = chassis_balance_arm;
    }
    /* 非 MATURE (急停/异常/断关节) 立即停蜂鸣 */
    if (chassis.ctx.mode != CHASSIS_MODE_MATURE && chassis.buzzer != NULL)
        AlarmSetStatus(chassis.buzzer, ALARM_OFF);

    /* USB 主机命令 (无云台板时直接作速度/航向角速度参考) */
    if (chassis.host_cmd != 0 && chassis.ctx.mode == CHASSIS_MODE_MATURE)
    {
        float vx = chassis.host_cmd->v;
        float az = chassis.host_cmd->w;
        chassis.ctx.ref.speed_ref = vx;
        chassis.ctx.ref.yaw_rate_ref = az;
        chassis.ctx.ref.position_ref += vx * dt;
        chassis.ctx.ref.yaw_ref += az * dt;
        while (chassis.ctx.ref.yaw_ref > 3.14159265f)
            chassis.ctx.ref.yaw_ref -= 6.28318531f;
        while (chassis.ctx.ref.yaw_ref < -3.14159265f)
            chassis.ctx.ref.yaw_ref += 6.28318531f;
    }

    /* Mature 控制: LQR + 腿长 PID + 输出链; 其余模式保持安全 */
    {
        uint8_t safe = 1U;
        /* 离开 MATURE 或已 arm 时撤销驻车保持的快照 (下次进 MATURE 重新取) */
        if (chassis.ctx.mode != CHASSIS_MODE_MATURE || chassis_balance_arm)
            park_hold_init = 0U;
        if (chassis.control_ready && chassis_balance_arm &&
            chassis.estimator.valid && !chassis_hard_stop &&
            chassis.ctx.mode == CHASSIS_MODE_MATURE)
        {
            /* 1kHz 热路径临时量放静态区 (本任务单线程, 且每拍都会重新赋值/memset) */
            static float leg_len[CHASSIS_LEG_NUM];
            int i;
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                leg_len[i] = chassis.estimator.joints.leg[i].length;
                handover_observation.length[i] = leg_len[i];
                handover_observation.swing[i] = chassis.estimator.joints.leg[i].swing;
                handover_observation.swing_rate[i] = chassis.estimator.joints.leg[i].swing_dot;
                handover_observation.support[i] = chassis.estimator.support.force[i];
                handover_observation.on_ground[i] = chassis.detect.on_ground[i];
            }
            handover_observation.pitch = chassis.ctx.state.theta_b;
            handover_observation.pitch_rate = chassis.ctx.state.theta_b_dot;
            handover_observation.roll = chassis.raw.imu.roll;
            handover_observation.speed = chassis.ctx.state.s_dot;
            handover_observation.support_valid = chassis.estimator.support.valid;
            StandupHandover_Observe(&standup_handover, &handover_observation,
                (0.5f * MODEL_M_BODY + MODEL_M_LEG_L + MODEL_M_WHEEL) * 9.81f, dt);
            /* 摆正阶段只保持入口高度；抬升到有效腿长且双轮承重后，
             * 直接缓交 LQR。phase 2 是输出缓交，不再独立保持弱摆角控制。 */
            if (standup_active)
            {
                uint32_t su_now = HAL_GetTick();
                float roll_now = chassis.raw.imu.roll;
                int stbl = 1;
                /* 水平速度硬保护: 起身过程中车体基本不该有速度 (正常 <0.1m/s,
                 * 后滑实测 0.25m/s 已算异常)。主判据 = 估计车体速度 s_dot
                 * (KF: IMU 加速度预测 + 已修正 relative 符号的轮速里程计 +
                 * 滑移 trust), 台架轮子打滑/空转不会误触发。轮速只保留
                 * 0.6m/s 绝对兜底, 防止真跑飞时 KF 还没跟上。 */
                {
                    float v_l = chassis.raw.wheel_omega[0] *
                                WHEEL_DIR_SIGN_LEFT * MODEL_R_WHEEL;
                    float v_r = chassis.raw.wheel_omega[1] *
                                WHEEL_DIR_SIGN_RIGHT * MODEL_R_WHEEL;
                    float v_ground = 0.5f * (v_l + v_r);
                    float v_body = chassis.ctx.state.s_dot;
                    chassis_dbg_v_ground = v_ground;
                    chassis_dbg_v_body = v_body;
                    chassis_dbg_w_l = chassis.raw.wheel_omega[0];
                    chassis_dbg_w_r = chassis.raw.wheel_omega[1];
                    /* 主判据: 估计车体速度 s_dot (KF 融合, relative 符号已修正)。
                     * 台架上轮子会打滑/空转, 轮速本身不代表车的速度 —— 实测
                     * 车已稳住, 轮速抖到 0.36m/s 就把全车失能了。
                     * 轮速保留 0.6m/s 绝对兜底: 真跑飞时 KF 可能还没跟上。 */
#if STANDUP_SPEED_GUARD
                    if (isfinite(v_body) && fabsf(v_body) > STANDUP_SPEED_STOP)
                    {
                        chassis_hard_stop = 1U;
                    }
                    if (isfinite(v_ground) &&
                        fabsf(v_ground) > STANDUP_SPEED_WHEEL_STOP)
                    {
                        chassis_hard_stop = 1U;
                    }
#endif
                    /* 记录本次起身两腿中的最大腿长 (峰值), 用来看实际伸到多高 */
                    {
                        float l0 = chassis.estimator.joints.leg[0].length;
                        float l1 = chassis.estimator.joints.leg[1].length;
                        float lm = 0.0f;
                        if (isfinite(l0)) lm = l0;
                        if (isfinite(l1) && l1 > lm) lm = l1;
                        if (lm > chassis_dbg_len_max) chassis_dbg_len_max = lm;
                    }
                }
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    const LegState_t *leg = &chassis.estimator.joints.leg[i];
                    if (!isfinite(leg->swing) || fabsf(leg->swing) > 0.10f ||
                        fabsf(leg->swing_dot) > 3.00f)
                        stbl = 0;
                }
                if (fabsf(chassis.ctx.state.theta_b) > 0.20f ||
                    fabsf(chassis.ctx.state.theta_b_dot) > 1.00f)
                    stbl = 0;
                if (!isfinite(roll_now) ||
                    fabsf(roll_now) > 20.0f * 0.017453292519943295f)
                    stbl = 0;

                if (standup_phase == 0U)
                {
                    /* 必须先把两条腿摆正 (|θ|<5.7°, 速率<0.5) 并保持 0.2s,
                     * 才允许进入伸腿。摆角没复位就伸腿, 腿长-摆角耦合会把摆角
                     * 越推越偏, 交接时 LQR 根本接不住。 */
                    if (stbl)
                    {
                        if (standup_stable_cnt < 200U)
                            standup_stable_cnt++;
                    }
                    else
                    {
                        standup_stable_cnt = 0U;
                    }
#if !STANDUP_SWING_ONLY
                    if (standup_stable_cnt >= 200U)
                        standup_phase = 1U;
#endif
                }
                /* 保持抬升控制直到双轮承重确认，不先切到弱摆角/低支撑力的
                 * 独立 phase 2。交接在本拍起身输出算完后启动。 */
                /* 未完成起身/承重交接超过 STANDUP_TIMEOUT_MS 则锁存失能。
                 * 不因达到腿长门限绕过超时；swing-only 调试不受此限制。 */
#if !STANDUP_SWING_ONLY
                if ((uint32_t)(su_now - standup_t0) > STANDUP_TIMEOUT_MS)
                {
                    chassis_hard_stop = 1U;
                }
#endif
            }
            /* 腿长参考: 摆正阶段 = 入口 + 5mm; 抬升阶段 = LEG_NOMINAL。
             * 限速 LEG_RAISE_RATE, 防止参考阶跃。
             * 抬升中摆角必须夹住: 腿长-摆角强耦合(∂θ/∂q_rear≈0.57), 摆角一旦
             * 超过 ~20° 机构会翻过死点, 实测左腿冲到 421mm/摆角 −74° 后故障。
             * 任一腿 |摆角| > 12° 时暂停伸腿(参考停在实测值), 等能量整形把摆角
             * 拉回来再继续。 */
            {
                int swing_ok = 1;
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    float sw = chassis.estimator.joints.leg[i].swing;
                    if (!isfinite(sw) || fabsf(sw) > 12.0f * 0.017453292519943295f)
                        swing_ok = 0;
                }
                if (standup_active && (standup_phase == 1U || standup_phase == 2U))
                    standup_swing_ok = swing_ok;
            }
            if (standup_active || !CHASSIS_LQR_ENABLE)
            {
                const float slew = LEG_RAISE_RATE * dt;
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    float ref = standup_len_ref[i];
                    float desired;
                    if (standup_active)
                    {
                        /* 竖直投影: 控制的是腿的竖直高度 h = l·cosθ。
                         * 摆正阶段 h 保持入口值, 腿摆回 0° 时腿长参考
                         * h/cosθ 随之缩短, 车体高度不动; 抬升阶段 h 按
                         * LEG_RAISE_RATE 爬到 200mm, 再折成腿长。
                         * 这样摆角变化不会把车体高度带跑。 */
                        float sw = chassis.estimator.joints.leg[i].swing;
                        float ct;
                        float h_tgt;
                        if (!isfinite(sw)) sw = 0.0f;
                        if (standup_phase == 0U)
                        {
                            h_tgt = standup_h0[i];
                        }
                        else if (!standup_swing_ok)
                        {
                            h_tgt = standup_h_ref[i]; /* 摆角超限: 高度保持 */
                        }
                        else
                        {
                            standup_h_ref[i] += slew;
                            if (standup_h_ref[i] > STANDUP_H_TARGET)
                                standup_h_ref[i] = STANDUP_H_TARGET;
                            h_tgt = standup_h_ref[i];
                        }
                        ct = cosf(sw);
                        if (ct < 0.5f) ct = 0.5f;
                        desired = h_tgt / ct;
                    }
                    else
                    {
                        desired = LEG_NOMINAL;
                    }
                    /* 腿长参考统一限速, 防止摆角变化把参考阶跃 */
                    if (desired > ref + slew)
                        ref += slew;
                    else if (desired < ref - slew)
                        ref -= slew;
                    else
                        ref = desired;
                    if (ref < LEG_KIN_LEN_MIN) ref = LEG_KIN_LEN_MIN;
                    if (ref > LEG_KIN_LEN_MAX) ref = LEG_KIN_LEN_MAX;
                    standup_len_ref[i] = ref;
                    chassis.ctx.ref.leg_len[i] = ref;
                }
            }
            /* 重力前馈: 必须与起身阶段同相位, 不能固定 1。
             * - 摆正阶段(phase 0): 腿在摆动、车体由架子承载, 前馈 = 0。
             *   否则腿长方向的 80N 力会通过机构耦合进摆角, 激励振荡,
             *   还可能把车提前顶离架子, 轮子失去附着 -> 打滑;
             * - 抬升阶段(phase 1): 按实测腿长进度 0->1 线性增大, 与伸腿同相位;
             * - 站立/LQR 阶段: 1。
             * 过冲保护用连续衰减(超参考 0~30mm 线性降到 0), 不能用开关式,
             * 否则前馈通断会激励出低频振荡。 */
            {
                float ff = 1.0f;
                if (standup_active)
                {
                    if (standup_phase == 0U)
                    {
                        ff = 0.0f;
                    }
                    else
                    {
                        /* 抬升阶段前馈给满 (托住车重)。折叠段的突破靠
                         * standup_break_scale, 不靠这里。按误差门控会让
                         * 前馈随误差缩小而衰减, 腿在 158~160mm 就顶不上去了
                         * (实测误差 12mm 时只剩 26N)。 */
                        ff = 1.0f;
                    }
                }
                standup_ff_scale = ff; /* 调试可见 */
                /* 过冲保护对 LQR 阶段同样生效: 长腿时(接近全伸)满前馈 80N
                 * 会让腿缓慢外伸 30~40mm 再回收(仿真实测 l=0.32 时冲到 0.358),
                 * 实车会撞机械限位。腿长超过参考就连续衰减前馈把它压住。
                 * 起身阶段收紧到 10mm: 实测前馈 79N 在参考 187mm 处仍把腿
                 * 继续顶到 196mm, 机构在 190mm 以上摆角会发散/折叠。 */
                if (ff > 0.0f)
                {
                    float over_range = (standup_active && standup_phase == 1U)
                                           ? 0.010f : 0.030f;
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        float over = chassis.estimator.joints.leg[i].length -
                                     chassis.ctx.ref.leg_len[i];
                        if (over > 0.0f)
                        {
                            float sc = 1.0f - over / over_range;
                            if (sc < 0.0f) sc = 0.0f;
                            if (sc < ff) ff = sc;
                        }
                    }
                }
                /* 总系数: phase 0 = 0, 抬升/保持 = STANDUP_GRAVITY_FF_SCALE。
                 * 不能乘 chassis_gravity_ff_scale: 该全局默认 0, 只能由
                 * Ozone/USB 设置, USB 不通时起身就完全没有前馈。 */
                chassis.leg_ctrl.gravity_scale = ff * STANDUP_GRAVITY_FF_SCALE;
            }
            /* 抬升/保持阶段伸展助力: 车重完全压到腿上后, 位置环在最后
             * 几毫米只有几牛的余量, 顶不过关节摩擦/车重, 腿会停住。
             * 保持阶段也必须保留: 实测 phase 2 一关助力, 腿就从 165 掉到
             * 155 静止 (参考 170), 车体始终起不来。 */
            chassis.leg_ctrl.extend_assist =
                (standup_active && (standup_phase == 1U || standup_phase == 2U))
                    ? 1.0f : 0.0f;
            /* 抬升阶段执行路径: 实车验证过的是 位置PID + 重力前馈 + 突破力 +
             * 伸展助力 的组合 (曾实测把腿顶到 187~196mm 并离架)。
             * 速度环 (vel_ref>0) 只在仿真里验证过: 实车积分限幅 60N/腿 < 车重
             * 158N/2, 没有前馈时根本顶不起车; 有前馈时积分又会在被架住期间
             * 涨满, 离架瞬间弹出去。2026-12-06 实车实测卡在 150mm 后 15s 超时,
             * 故默认关闭, 保留代码供以后在前馈可靠时再启用。 */
#ifndef STANDUP_USE_VELOCITY_LOOP
#define STANDUP_USE_VELOCITY_LOOP 0
#endif
#if STANDUP_USE_VELOCITY_LOOP
            chassis.leg_ctrl.vel_ref =
                (standup_active && standup_phase == 1U) ? LEG_RAISE_RATE : 0.0f;
#else
            chassis.leg_ctrl.vel_ref = 0.0f;
#endif
            /* 腿长 PID 与 DM 反馈同为 500Hz; 1kHz 调用会让 D 项在两次相同
             * 测量之间跳变, 引起高频振荡 */
            if ((tick % 2U) == 0U && (standup_active || !CHASSIS_LQR_ENABLE))
            {
                float roll_off[CHASSIS_LEG_NUM] = {0.0f, 0.0f};
                float roll = chassis.raw.imu.roll;
                float roll_rate = chassis.raw.imu.gyro[0];
                /* roll 差动调平: 以偏移量叠加到腿长参考, 不改基准参考 */
                if (isfinite(roll) && isfinite(roll_rate))
                {
                    /* roll 差动腿长: 加大权限与阻尼 (原来 0.40/±35mm 实测
                     * 起身时左右晃)。0.8 m/rad -> 每度 roll 差动约 14mm,
                     * 阻尼 0.06 抑制晃动, 限幅 ±50mm (约 3.5°)。 */
                    float d = STANDUP_ROLL_KP * roll + STANDUP_ROLL_KD * roll_rate;
                    if (d > STANDUP_ROLL_MAX) d = STANDUP_ROLL_MAX;
                    if (d < -STANDUP_ROLL_MAX) d = -STANDUP_ROLL_MAX;
                    roll_off[LEG_SIDE_LEFT] = -d;
                    roll_off[LEG_SIDE_RIGHT] = +d;
                }
                /* 突破推力: 折叠段(约 130~165mm)静摩擦 >90N, 而位置环 Kp=400
                 * 在 20mm 误差时只有 8N, 顶不动; 这里叠加一个恒定的突破推力。
                 * 关键: 静摩擦一旦破, 阻力骤降, 95N 若继续顶, 腿会以远高于
                 * 参考斜坡(30mm/s)的速度冲出去, 撞上速度保护/超调保护被清零,
                 * 力重建后再冲 -> 0↔225N 的粘滑极限环 (实测 145~158mm 反复
                 * 震荡)。所以腿一旦真的动起来(滤波速率 >30mm/s)就认定静摩擦
                 * 已破, 40ms 内把突破力撤干净, 交给重力前馈+PID 继续伸腿;
                 * 速率回落到 8mm/s 以下才重新缓慢加载 (0.67s), 形成滞环。 */
                {
                    float l_avg = 0.5f * (chassis.estimator.joints.leg[0].length +
                                          chassis.estimator.joints.leg[1].length);
                    float err_avg = 0.5f *
                        ((chassis.ctx.ref.leg_len[0] - chassis.estimator.joints.leg[0].length) +
                         (chassis.ctx.ref.leg_len[1] - chassis.estimator.joints.leg[1].length));
                    float rate_max;
                    int moving;
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        float ld = chassis.estimator.joints.leg[i].length_dot;
                        if (isfinite(ld))
                            standup_len_rate_f[i] +=
                                (ld - standup_len_rate_f[i]) * (0.002f / 0.022f);
                    }
                    rate_max = fmaxf(fabsf(standup_len_rate_f[0]),
                                     fabsf(standup_len_rate_f[1]));
                    if (!isfinite(rate_max))
                        rate_max = 0.0f;
                    if (rate_max > 0.030f)
                        standup_break_moving = 1U;
                    else if (rate_max < 0.008f)
                        standup_break_moving = 0U;
                    moving = standup_break_moving;
                    /* 接近目标(165mm)就提前撤力, 交接 LQR 前必须撤干净:
                     * 否则 LQR 接管后残余推力会继续顶腿 (实测左腿冲到 307mm)。 */
                    int need = standup_active && (standup_phase == 1U) &&
                               isfinite(l_avg) && isfinite(err_avg) &&
                               l_avg < 0.165f && err_avg > 0.005f && !moving;
                    if (need)
                        standup_break_scale += 0.0030f;   /* 约 0.67s 加到满 */
                    else if (moving && standup_active)
                        standup_break_scale -= 0.0500f;   /* 破静摩擦: ~40ms 撤完 */
                    else if (standup_active)
                        standup_break_scale -= 0.0040f;   /* 交接前: 约 0.5s 撤完 */
                    else
                        standup_break_scale -= 0.0100f;   /* 已交接: 立即撤 */
                    if (standup_break_scale > 1.0f) standup_break_scale = 1.0f;
                    if (standup_break_scale < 0.0f) standup_break_scale = 0.0f;
                    chassis.leg_ctrl.breakaway = 95.0f * standup_break_scale;
                }
                /* 起身悬空: 腿的等效质量只有腿+轮子, 120 N·s/m 阻尼会在
                 * 正常伸展速度 (0.3~1.3 m/s) 下产生 36~156 N 反向力,
                 * 把推进力抵消 → 33 Hz 粘滑抖动。悬空阶段降到 40,
                 * 承重进 LQR 后再恢复到 120。 */
                chassis.leg_ctrl.damp = 40.0f;
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    LegLengthCtrl_Update(&chassis.leg_ctrl, i,
                                         &chassis.estimator.joints.leg[i],
                                         chassis.ctx.ref.leg_len[i] + roll_off[i],
                                         0.002f);
                /* 左右腿长差保护: 伸腿时一条腿被架空会先冲出去 (实测右腿
                 * 30ms 内比左腿多走 19mm, 最后冲到 167mm 摆角 -40°)。
                 * 超前超过 25mm 就撤掉超前腿的外推力, 等另一条腿跟上,
                 * 而不依赖两个独立 PID 各自的积分把腿拉回来。
                 * 注意不能收得太紧: 一条腿助力不足/被架住时, 强制等它会让
                 * 车体一直离不了架; 交接判据已按论文允许两腿差 40mm、用平均
                 * 腿长接管, 这里只做防"单腿冲出去"的粗保护。 */
                {
                    float dl = chassis.estimator.joints.leg[0].length -
                               chassis.estimator.joints.leg[1].length;
                    if (dl > 0.025f && chassis.leg_ctrl.force[0] > 0.0f)
                    {
                        chassis.leg_ctrl.force[0] = 0.0f;
                        PIDReset(&chassis.leg_ctrl.pid[0]);
                    }
                    if (dl < -0.025f && chassis.leg_ctrl.force[1] > 0.0f)
                    {
                        chassis.leg_ctrl.force[1] = 0.0f;
                        PIDReset(&chassis.leg_ctrl.pid[1]);
                    }
                }
                /* 抬升阶段摆角超限保护: 只暂停腿长参考还不够——速度环仍会按
                 * 30mm/s 继续顶腿, 腿长方向的力经雅可比耦合进摆角, 摆角一旦
                 * 冲过死点机构就翻过去 (实测左腿 421mm/摆角 -74° 后故障)。
                 * 这里直接撤掉向外的推力并清速度环积分; 向里收的力不限制。 */
                if (standup_active && standup_phase == 1U && !standup_swing_ok)
                {
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        if (chassis.leg_ctrl.force[i] > 0.0f)
                            chassis.leg_ctrl.force[i] = 0.0f;
                        chassis.leg_ctrl.vel_integ[i] = 0.0f;
                    }
                }
                /* 摆正阶段(phase 0)腿悬空在台架上, 不承重。腿长环 Kp=2000 是按
                 * 承重工况整定的, 悬空时一个 5mm 参考误差就会把力打到 ±80N 并
                 * 来回振荡, 这个力经雅可比耦合进摆角, 把能量整形的 +6.8N·m 摆矩
                 * 抵消掉, 腿卡在 -6° 摆不过竖直。摆正阶段腿长只许"轻持", 限幅
                 * ±25N, 抬升阶段(phase 1)才放开到 130N 去顶车。 */
                if (standup_active && standup_phase == 0U)
                {
                    /* phase 0 摆正: 限力 ±50N。
                     * 原为 ±8N, 压不住摆矩经雅可比耦合到腿长方向的扰动
                     * (实测 147->212mm/-30° 过死点)。摆矩限幅提到 6N·m 后
                     * 折算 ~40N, 腿长环要留足余量; 50N/腿=100N < 车重 158N,
                     * 不会把车顶离台架。承重后的缓交不再撤掉支撑力。 */
                    const float lim = 50.0f;
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        float f = chassis.leg_ctrl.force[i];
                        if (f > lim) f = lim;
                        if (f < -lim) f = -lim;
                        chassis.leg_ctrl.force[i] = f;
                    }
                }
            }
            if (standup_active || !CHASSIS_LQR_ENABLE)
            {
                /* 起身/调试阶段: 腿长环伸腿 + 摆角保持在 0°(竖直)。
                 * 轮子要跟着摆角一起转: 腿往后摆时轮子往后滚, 否则轮子被
                 * 地面/抱死挡住, 腿根本摆不动。用一个和摆角误差同向的
                 * 小轮矩做跟随(正的 u 为前进, 所以取负号)。
                 * 注意: 必须把 safe 置 0, 否则 MotorSafeHold 会把力矩清零。 */
                static ChassisVirtualInput_t u0;
                memset(&u0, 0, sizeof(u0));
                if ((tick % 2U) == 0U)
                {
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        const LegState_t *leg = &chassis.estimator.joints.leg[i];
                        float l = leg->length, th = leg->swing, thd = leg->swing_dot;
                        float m_leg = (i == LEG_SIDE_LEFT) ? MODEL_M_LEG_L
                                                           : MODEL_M_LEG_R;
                        float th_w, thd_w, Iw, J_leg, mgl, E;
                        float m_theta;
                        if (!isfinite(l) || l < 0.05f)
                        {
                            hiptest_m_theta[i] = 0.0f;
                            continue;
                        }
                        if (!isfinite(th)) th = 0.0f;
                        if (!isfinite(thd)) thd = 0.0f;
                        /* 能量整形 (修正版, 讲义式151):
                         * - 腿挂在会俯仰的车体上, 势能必须用**世界系角**
                         *   θ_w = θ_leg − θ_b。之前用机体坐标 θ_leg, 车体一
                         *   俯仰 E/E* 就算错, 泵进去的能量不对;
                         * - 动能加上轮子自身转动惯量 I_w = ½·m_w·r²;
                         * - τ = −k(E−E*)·θ̇_w, 另加阻尼与近直立回中 PD;
                         * - pitch 的反作用由轮子俯仰环接住 (相外环)。
                         * 死点注意: θ_w/l 在拟合域外不可信, 由摆角暂停、
                         * 关节域特判和摆角回中兜底。 */
                        th_w = th - chassis.ctx.state.theta_b;
                        thd_w = thd - chassis.ctx.state.theta_b_dot;
                        Iw = 0.5f * MODEL_M_WHEEL * 0.0735f * 0.0735f;
                        J_leg = (m_leg * 0.6f + MODEL_M_WHEEL) * l * l + Iw;
                        mgl = (m_leg * 0.5f + MODEL_M_WHEEL) * 9.81f * l;
                        if (standup_active && standup_phase == 0U)
                        {
                            /* 摆正阶段只用 PD, 且必须温和: 此时腿在台架上
                             * 基本不受力, 400 增益配 ±35N·m 限幅会把 5° 的
                             * 初始摆角打成高频振荡。降到 120 / ±10N·m。 */
                            m_theta = 120.0f * (0.0f - th_w) - 6.0f * thd_w;
                        }
                        else
                        {
                            E = 0.5f * J_leg * thd_w * thd_w + mgl * cosf(th_w);
                            m_theta = -60.0f * (E - mgl) * thd_w - 4.0f * thd_w;
                            if (fabsf(th_w) < 0.80f)
                                m_theta += 400.0f * (0.0f - th_w) - 6.0f * thd_w;
                        }
                        /* 静摩擦前馈: 小角度 PD 被关节静摩擦吃掉, 腿停在
                         * 差 1~2° 的位置。误差超过 0.6° 时叠加 2.5 N·m。 */
                        if (th_w > 0.01f)
                            m_theta -= 2.5f;
                        else if (th_w < -0.01f)
                            m_theta += 2.5f;
                        /* 摆矩限幅: 摆正阶段 6N·m; 抬升/保持阶段 20N·m。
                         * 折叠位(147mm)腿长方向杠杆约 0.15m/rad, 1N·m 摆矩
                         * 折算 6~7N 腿长等效力, 6N·m 约合 40N, 腿长环 50N 能压住。
                         * 实测 10N·m 会把腿长泵长过死点 (→~65N 扰动压不住);
                         * 3N·m 又刚好卡在关节静摩擦(折算约 3N·m)上推不动摆角。
                         * 6N·m 在两者之间: 能破静摩擦, 腿长环也压得住。 */
                        {
                            float m_lim = (standup_active && standup_phase == 0U)
                                              ? 6.0f : 20.0f;
                            if (m_theta > m_lim) m_theta = m_lim;
                            if (m_theta < -m_lim) m_theta = -m_lim;
                        }
                        hiptest_m_theta[i] = m_theta;
                    }
                }
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    u0.leg_torque[i] = hiptest_m_theta[i];
                /* 起身阶段轮子扭矩 = 腿力水平分量前馈 + 姿态 PD。
                 * 伸腿时腿力 F 在摆角 θ 下对车体的水平分力 = F·sinθ
                 * (θ>0 腿在后, 分力向前推车体; θ<0 腿在前, 向后推)。
                 * 轮子要在地面产生相反的力把车体钉住: 正轮矩=前进→地面反力
                 * 向前, 所以 τ = -R·F·sinθ。
                 * 姿态项 -(Kp·θ_b + Kd·θ̇_b): +轮矩→抬头, 抬头需要负轮矩。
                 * 不用 LQR 的位置/速度通道: 那两个环只在车体自由(倒立摆)时
                 * 成立, 台架上俯仰被托住, 它们是正反馈 —— 实测速度估计 1.1m/s
                 * 时速度项单独给 +5.9N·m, 车直接飞到 2m/s。
                 * phase 0 (摆正) 只做轮子跟随, 让机构不被轮子卡死。 */
                {
                    float thb = chassis.ctx.state.theta_b;
                    float thbd = chassis.ctx.state.theta_b_dot;
                    float att;
                    int w;
                    if (!isfinite(thb)) thb = 0.0f;
                    if (!isfinite(thbd)) thbd = 0.0f;
                    att = -(STANDUP_ATT_KP * thb + STANDUP_ATT_KD * thbd);
                    if (standup_phase == 0U)
                    {
                        /* 轮子跟随腿端点运动 (软速度环, ±1N·m):
                         * 腿摆角变化必然要求轮心水平移动; 轮子被卡死时摆矩
                         * 全部压进腿长方向 (折叠位耦合 >10N/N·m), 腿长被泵
                         * 过死点。跟随只消轮子自身阻力, 不去推车体。 */
                        for (w = 0; w < CHASSIS_LEG_NUM; w++)
                        {
                            const LegState_t *lg = &chassis.estimator.joints.leg[w];
                            float ld = isfinite(lg->length_dot) ? lg->length_dot : 0.0f;
                            float th = isfinite(lg->swing) ? lg->swing : 0.0f;
                            float thd = isfinite(lg->swing_dot) ? lg->swing_dot : 0.0f;
                            float l = isfinite(lg->length) ? lg->length : 0.15f;
                            float v_target = -ld * sinf(th) - l * thd * cosf(th);
                            float sign = (w == 0) ? WHEEL_DIR_SIGN_LEFT
                                                  : WHEEL_DIR_SIGN_RIGHT;
                            float v_meas =
                                chassis.raw.wheel_omega[w] * sign * MODEL_R_WHEEL;
                            float tq = STANDUP_WHEEL_FOLLOW_K * (v_target - v_meas);
                            if (tq > STANDUP_WHEEL_FOLLOW_MAX) tq = STANDUP_WHEEL_FOLLOW_MAX;
                            if (tq < -STANDUP_WHEEL_FOLLOW_MAX) tq = -STANDUP_WHEEL_FOLLOW_MAX;
                            u0.wheel_torque[w] = tq;
                        }
                    }
                    else
                    {
                        for (w = 0; w < CHASSIS_LEG_NUM; w++)
                        {
                            const LegState_t *lg = &chassis.estimator.joints.leg[w];
                            float F = chassis.leg_ctrl.force[w];
                            float th = isfinite(lg->swing) ? lg->swing : 0.0f;
                            float l = isfinite(lg->length) ? lg->length : 0.15f;
                            float h = l * cosf(th);
                            /* 轮子承重前 (h < 离架高度) 只给跟随级轮矩, 承重后
                             * 才放开姿态环, 否则会把车从台架上滚出去。 */
                            float lim = (h > STANDUP_WHEEL_RELEASE_H)
                                            ? STANDUP_WHEEL_TQ_LIMIT
                                            : STANDUP_WHEEL_TQ_LIMIT_UNLOADED;
                            float tq;
                            if (!isfinite(F)) F = 0.0f;
                            tq = att - MODEL_R_WHEEL * F * sinf(th);
                            if (!isfinite(tq)) tq = att;
                            if (tq > lim) tq = lim;
                            if (tq < -lim) tq = -lim;
                            u0.wheel_torque[w] = tq;
                        }
                    }
                    /* 偏航角速度阻尼: 左右腿粘滑/力不对称会通过差动轮矩
                     * 把车转走 (实测 φ 漂到 17°)。符号与 LQR 的 K[0][3]
                     * 一致: φ̇>0 -> 左轮 +、右轮 -, 抑制继续偏转。 */
                    {
                        float yaw_t = STANDUP_YAW_KD * chassis.ctx.state.phi_dot;
                        if (yaw_t > STANDUP_YAW_MAX) yaw_t = STANDUP_YAW_MAX;
                        if (yaw_t < -STANDUP_YAW_MAX) yaw_t = -STANDUP_YAW_MAX;
                        u0.wheel_torque[0] += yaw_t;
                        u0.wheel_torque[1] -= yaw_t;
                        if (u0.wheel_torque[0] > STANDUP_WHEEL_TQ_LIMIT)
                            u0.wheel_torque[0] = STANDUP_WHEEL_TQ_LIMIT;
                        if (u0.wheel_torque[0] < -STANDUP_WHEEL_TQ_LIMIT)
                            u0.wheel_torque[0] = -STANDUP_WHEEL_TQ_LIMIT;
                        if (u0.wheel_torque[1] > STANDUP_WHEEL_TQ_LIMIT)
                            u0.wheel_torque[1] = STANDUP_WHEEL_TQ_LIMIT;
                        if (u0.wheel_torque[1] < -STANDUP_WHEEL_TQ_LIMIT)
                            u0.wheel_torque[1] = -STANDUP_WHEEL_TQ_LIMIT;
                    }
                    /* 起身阶段不走 LQR 轮通道: 清积分, 交接后从干净状态开始 */
                    chassis.balance.i_sd = 0.0f;
                    chassis.balance.i_thb = 0.0f;
                    chassis.balance.int_on = 0U;
                    chassis.balance.int_hold = 0U;
                    bal_s_ref = chassis.ctx.state.s;
                    bal_s_ref_valid = 1U;
                }
                if (CHASSIS_LQR_ENABLE && standup_active && standup_phase == 1U &&
                    StandupHandover_Ready(&standup_handover, &handover_observation))
                {
                    float startup_input[4] = {u0.wheel_torque[0], u0.wheel_torque[1],
                                               u0.leg_torque[0], u0.leg_torque[1]};
                    StandupHandover_Start(&standup_handover, &handover_observation,
                                           startup_input);
                    standup_active = 0U;
                    standup_phase = 2U;
                    standup_stable_cnt = 0U;
                    bal_s_ref_valid = 0U;
                    standup_break_scale = 0.0f;
                    chassis.leg_ctrl.breakaway = 0.0f;
                    handover_soft_cnt = 0U;
                    handover_soft_init = 0U;
                    att_stable_cnt = 0U;
                    /* 保留每条腿的实测参考，不把左右腿强制跳到平均值。 */
                    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                        chassis.ctx.ref.leg_len[i] = leg_len[i];
                }
                (void)standup_wheel_tq;
                if (OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
                                    &u0, chassis.wheel_motors, chassis.leg_motors,
                                    1U) == 0)
                    safe = 0U;
            }
            else
            {
                /* 平衡位置: 完整 LQR, 轮子 + 腿矩都走 K 表。
                 * 位置参考分两段:
                 *   1) 交接过渡期 (缓交未完成或姿态还没稳定): 参考跟随实测 s,
                 *      位置通道不起作用;
                 *   2) 缓交完成且姿态稳定持续 0.3 s 后: 锁存当前位置为
                 *      "停止位置", 之后原地保持。不再要求速度先过零——车在
                 *      0.5~0.6 m/s 时永远等不到, 位置环就一直没工作。 */
                if (standup_handover.started)
                {
                    float sw = fmaxf(fabsf(chassis.ctx.state.theta_l[0]),
                                     fabsf(chassis.ctx.state.theta_l[1]));
                    float swd = fmaxf(fabsf(chassis.ctx.state.theta_l_dot[0]),
                                      fabsf(chassis.ctx.state.theta_l_dot[1]));
                    /* 阈值放宽: 实车自然配平 pitch 约 3° (0.05rad 太紧, 车
                     * 停了也锁不上); 摆角/角速度同步放宽, 让位置保持能在
                     * 车还慢慢走的时候介入。 */
                    int att_ok = isfinite(chassis.ctx.state.theta_b) &&
                                 isfinite(chassis.ctx.state.theta_b_dot) &&
                                 fabsf(chassis.ctx.state.theta_b) < 0.10f &&
                                 fabsf(chassis.ctx.state.theta_b_dot) < 0.50f &&
                                 sw < 0.15f && swd < 0.80f;
                    if (att_ok)
                    {
                        if (att_stable_cnt < 300U)
                            att_stable_cnt++;
                    }
                    else
                    {
                        att_stable_cnt = 0U;
                    }
                }
                else
                {
                    att_stable_cnt = 0U;
                }
                if (standup_handover.started &&
                    (standup_handover.alpha < 1.0f ||
                     att_stable_cnt < 300U))
                {
                    bal_s_ref = chassis.ctx.state.s;
                    bal_s_ref_valid = 0U;
                }
                else if (!bal_s_ref_valid)
                {
                    bal_s_ref = chassis.ctx.state.s;
                    bal_s_ref_valid = 1U;
                }
                chassis.ctx.ref.position_ref = bal_s_ref;
                /* 参考姿态: pitch=0; 摆角参考按论文 8.1 + 15.3 合成:
                 *   θ_ref = θ_static(h) + θ_trim
                 * θ_static: MJCF 子树质心解准静力平衡 (x_cog=0) 得到,
                 *   h=0.15~0.32 时 −0.58°~−0.68° (θ=0 时整机质心只在
                 *   轮轴前 1.47mm), 拟合 θ_static ≈ −0.0085 − 0.0106·h rad。
                 * θ_trim: 论文 15.3 的静态配平慢积分, k=0.07, 限幅 ±5°,
                 *   只在零速度指令、原地缓慢滑动时积累, 与平衡环解耦。
                 * 加速度前馈 k_ex·a_cmd 暂无 a_cmd 通路, 先留 0。 */
                {
                    float trim_pitch = 0.0f, trim_swing = 0.0f;
                    static float theta_trim; /* rad, 每次进入 LQR 清零 */
                    LQRTrim_Get(leg_len[0], leg_len[1], &trim_pitch, &trim_swing);
                    (void)trim_swing;
                    if (!isfinite(trim_pitch)) trim_pitch = 0.0f;
                    /* 论文 13.7: 接管瞬间 θbref = 当前实测俯仰, 然后按
                     * θ̇bmax = 3.0 rad/s 限速回零, 不在交接瞬间给阶跃。 */
                    if (!lqr_pitch_slew_init)
                    {
                        float pb = chassis.ctx.state.theta_b;
                        if (!isfinite(pb)) pb = 0.0f;
                        if (pb > 0.5f) pb = 0.5f;
                        if (pb < -0.5f) pb = -0.5f;
                        lqr_pitch_slew = pb;
                        lqr_pitch_slew_init = 1U;
                    }
                    {
                        /* 3.0 rad/s 会把 9° 交接俯仰在 50ms 内拉平, 俯仰误差
                         * 涨太快; 放慢到 0.7 rad/s (~0.22s), 配合软接管。 */
                        float pstep = 0.7f * dt;
                        float pd = trim_pitch - lqr_pitch_slew;
                        if (pd > pstep) lqr_pitch_slew += pstep;
                        else if (pd < -pstep) lqr_pitch_slew -= pstep;
                        else lqr_pitch_slew = trim_pitch;
                    }
                    chassis.ctx.ref.pitch = lqr_pitch_slew;
                    chassis.ctx.ref.pitch_dot = 0.0f;
                    if (!lqr_swing_slew_init)
                    {
                        theta_trim = 0.0f;
                        /* 交接瞬间参考 = 实测摆角: 腿摆误差从 0 开始, 避免
                         * 60 N·m/rad 的腿矩在交接瞬间给一个力矩阶跃
                         * (实测现象: 交接后车头立刻猛抬)。之后限速爬向
                         * theta_static。 */
                        for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        {
                            float th = chassis.estimator.joints.leg[i].swing;
                            if (!isfinite(th)) th = 0.0f;
                            if (th > 0.50f) th = 0.50f;
                            if (th < -0.50f) th = -0.50f;
                            lqr_swing_slew[i] = th;
                        }
                        lqr_swing_slew_init = 1U;
                    }
                    {
                        float h0 = chassis.estimator.joints.leg[0].length *
                                   cosf(chassis.estimator.joints.leg[0].swing);
                        float h1 = chassis.estimator.joints.leg[1].length *
                                   cosf(chassis.estimator.joints.leg[1].swing);
                        float h_avg = 0.5f * (h0 + h1);
                        float theta_static;
                        float serr;
                        uint8_t standing;
                        if (!isfinite(h_avg) || h_avg < 0.10f || h_avg > 0.34f)
                            h_avg = 0.19f;
                        theta_static = -0.0085f - 0.0106f * h_avg;
                        serr = chassis.ctx.ref.position_ref - chassis.ctx.state.s;
                        standing = (fabsf(chassis.ctx.ref.speed_ref) < 1.0e-3f &&
                                    fabsf(chassis.ctx.state.s_dot) < 0.30f &&
                                    fabsf(chassis.ctx.state.theta_b_dot) < 0.50f) ? 1U : 0U;
                        if (standing && isfinite(serr))
                        {
                            /* theta_trim 先关掉: 实车现象是"静止约 10s 后突然往后加速",
                             * 和这个 ~10s 时间常数的积分器完全吻合; 先禁用确认它是不是
                             * 后加速的来源 (参考只剩 theta_static≈-0.5°)。 */
                            theta_trim += 0.0f * serr * dt;
                            if (theta_trim > 0.0873f) theta_trim = 0.0873f;
                            if (theta_trim < -0.0873f) theta_trim = -0.0873f;
                        }
                        if (!isfinite(theta_trim))
                            theta_trim = 0.0f;
                        /* 参考限速 0.15 rad/s (~8.6°/s) 爬向目标, 避免阶跃 */
                        {
                            float step = 0.15f * dt;
                            for (i = 0; i < CHASSIS_LEG_NUM; i++)
                            {
                                float target = theta_static + theta_trim;
                                float d = target - lqr_swing_slew[i];
                                if (d > step)
                                    lqr_swing_slew[i] += step;
                                else if (d < -step)
                                    lqr_swing_slew[i] -= step;
                                else
                                    lqr_swing_slew[i] = target;
                                chassis.ctx.ref.leg_swing[i] = lqr_swing_slew[i];
                                chassis.ctx.ref.leg_swing_dot[i] = 0.0f;
                            }
                        }
                    }
                }
                StandupHandover_Update(&standup_handover, &handover_observation, dt);
                if (standup_handover.started)
                {
                    const float max_step = LEG_RAISE_RATE * dt;
                    for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                    {
                        float target = standup_handover.height_ref[i] /
                            fmaxf(cosf(handover_observation.swing[i]), 0.5f);
                        float delta = target - chassis.ctx.ref.leg_len[i];
                        delta = fmaxf(-max_step, fminf(max_step, delta));
                        chassis.ctx.ref.leg_len[i] += delta;
                    }
                    standup_phase = standup_handover.alpha < 1.0f ? 2U : 3U;
                }
                /* LQR 阶段的腿长支撑: LQR 的 4 个输入只有轮矩和摆矩, 车重必须
                 * 由腿长环的轴向力托住。之前这里不调用 LegLengthCtrl, force 停留
                 * 在交接瞬间的旧值 —— 交接后腿失去支撑/力矩突变, 实测四个 DM
                 * 直接掉线。参考从各腿实测值限速升高, 前馈托住车重。 */
                {
                    /* 前馈带过冲衰减 (与起身阶段一致): 腿长超过冻结参考
                     * 0~30mm 时前馈线性降到 0。没有这一步, 满前馈 79N 会
                     * 比实际支撑多一点点, 腿在 LQR 阶段缓慢外伸 (实测交接
                     * 后 0.19->0.215m), 几何变化又把摆角带发散。 */
                    float ff = STANDUP_GRAVITY_FF_SCALE;
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        float over = chassis.estimator.joints.leg[i].length -
                                     chassis.ctx.ref.leg_len[i];
                        if (over > 0.0f)
                        {
                            float sc = 1.0f - over / 0.030f;
                            if (sc < 0.0f) sc = 0.0f;
                            if (sc < ff) ff = sc;
                        }
                    }
                    chassis.leg_ctrl.gravity_scale = ff;
                }
                chassis.leg_ctrl.vel_ref = 0.0f;
                /* LQR 阶段腿长环恢复权限 (此前三项全 0, 腿一被腿矩压下去
                 * 就出不来折叠段, 实测 K 表腿矩 +3.6 N·m 时腿长掉到 128mm):
                 * - extend_assist: 误差 >3mm 时软加最多 22N, 到 3mm 内自动消失;
                 * - breakaway: 仅当某腿 <148mm (折叠段) 时按陷入深度给最多 90N,
                 *   正常站立时为 0, 不会把车体顶起来。 */
                chassis.leg_ctrl.extend_assist = 1.0f;
                {
                    float l0 = chassis.estimator.joints.leg[0].length;
                    float l1 = chassis.estimator.joints.leg[1].length;
                    float lmin = fminf(l0, l1);
                    float brk = 0.0f;
                    if (isfinite(lmin) && lmin < 0.148f)
                    {
                        brk = 90.0f * (0.148f - lmin) / 0.020f;
                        if (brk > 90.0f) brk = 90.0f;
                        if (brk < 0.0f) brk = 0.0f;
                    }
                    chassis.leg_ctrl.breakaway = brk;
                }
                if ((tick % 2U) == 0U)
                {
                    /* MATURE 滚转环: 输出左右腿长差, 叠加到限速后的腿长参考。
                     * tan γ = (hl-hr)/W, 正 γ(左高) -> ∆hroll<0 -> 左短右长。 */
                    float roll_off[CHASSIS_LEG_NUM] = {0.0f, 0.0f};
                    {
                        float g = chassis.raw.imu.roll;
                        float gd = chassis.raw.imu.gyro[0];
                        float tg = tanf(g);
                        if (isfinite(tg) && isfinite(gd))
                        {
                            mature_roll_integral += MATURE_ROLL_KI * (0.0f - tg) * 0.002f;
                            if (mature_roll_integral > MATURE_ROLL_MAX)
                                mature_roll_integral = MATURE_ROLL_MAX;
                            if (mature_roll_integral < -MATURE_ROLL_MAX)
                                mature_roll_integral = -MATURE_ROLL_MAX;
                            {
                                float dh = MATURE_ROLL_KP * (0.0f - tg) +
                                           MATURE_ROLL_KD * (0.0f - gd) +
                                           mature_roll_integral;
                                if (dh > MATURE_ROLL_MAX) dh = MATURE_ROLL_MAX;
                                if (dh < -MATURE_ROLL_MAX) dh = -MATURE_ROLL_MAX;
                                roll_off[LEG_SIDE_LEFT] = dh;   /* 左腿 +∆hroll */
                                roll_off[LEG_SIDE_RIGHT] = -dh; /* 右腿 -∆hroll */
                            }
                        }
                    }
                    /* 承重平衡: 恢复车体质量对应的阻尼 */
                    chassis.leg_ctrl.damp = standup_handover.started ?
                        40.0f + 80.0f * standup_handover.alpha : 120.0f;
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        LegLengthCtrl_Update(&chassis.leg_ctrl, i,
                                             &chassis.estimator.joints.leg[i],
                                             chassis.ctx.ref.leg_len[i] + roll_off[i],
                                             0.002f);
                }
                /* 正式 LQR 平衡: 全通道, 控制律严格等于辨识的 Q/R 解。
                 * 轮子行摆角列的运行时缩放已去掉 —— 它把腿摆模态推到了
                 * 右半平面 (见 BalanceControl_Update 顶部说明)。 */
                chassis.ctx.ref.gain_mask = 0x3FFU;
                /* LQR 阶段速度保护 (与起身阶段同阈值): 车体速度 >0.7 或
                 * 轮速 >1.2 立即全车失能, 防止再出现跑到 3m/s 翻车。 */
                {
                    float vb = chassis.ctx.state.s_dot;
                    float vl = chassis.raw.wheel_omega[0] *
                               WHEEL_DIR_SIGN_LEFT * MODEL_R_WHEEL;
                    float vr = chassis.raw.wheel_omega[1] *
                               WHEEL_DIR_SIGN_RIGHT * MODEL_R_WHEEL;
                    float vg = 0.5f * (vl + vr);
                    chassis_dbg_v_body = vb;
                    chassis_dbg_v_ground = vg;
#if STANDUP_SPEED_GUARD
                    if ((isfinite(vb) && fabsf(vb) > STANDUP_SPEED_STOP) ||
                        (isfinite(vg) && fabsf(vg) > STANDUP_SPEED_WHEEL_STOP))
                        chassis_hard_stop = 1U;
#endif
                }
                /* 交接过渡期速度误差钳位: 速度增益 ~19.4, 轮矩 3 N·m 只够
                 * 0.155 m/s 误差; 缓交期间且车体未静止时钳到 ±0.12
                 * (速度项 ≤2.3 N·m), 防止残速把轮子顶满。缓交完成且
                 * |s_dot|<0.1 持续 100ms (位置参考锁存后) 恢复正常。 */
                chassis.balance.speed_err_limit =
                    (standup_handover.started &&
                     (standup_handover.alpha < 1.0f ||
                      standup_handover.still_time < 0.100f)) ? 0.12f : 1.0f;
                /* 缓交完成且双轮承重后才允许稳态积分；失去承重立即清零。 */
                BalanceControl_SetIntegralEnabled(&chassis.balance,
                    (!standup_handover.started || standup_handover.alpha >= 1.0f) &&
                    chassis.ctx.detect.on_ground[0] && chassis.ctx.detect.on_ground[1]);
                if (BalanceControl_Update(&chassis.balance, &chassis.ctx.state,
                                          &chassis.ctx.ref, leg_len,
                                          &chassis.virtual_input) == 0)
                {
                    if (standup_handover.started)
                    {
                        float input[4] = {chassis.virtual_input.wheel_torque[0],
                                          chassis.virtual_input.wheel_torque[1],
                                          chassis.virtual_input.leg_torque[0],
                                          chassis.virtual_input.leg_torque[1]};
                        StandupHandover_Blend(&standup_handover, input);
                        for (i = 0; i < CHASSIS_LEG_NUM; ++i)
                        {
                            chassis.virtual_input.wheel_torque[i] =
                                fmaxf(-STANDUP_WHEEL_TQ_LIMIT,
                                      fminf(STANDUP_WHEEL_TQ_LIMIT, input[i]));
                            chassis.virtual_input.leg_torque[i] =
                                fmaxf(-20.0f, fminf(20.0f, input[i + 2]));
                        }
                    }
                    /* 腿摆角 PD 已经并入 BalanceControl 的 LQR 腿矩两行
                     * (LQR_LEG_SW_KP/KD, 世界系 θ_w = θ_leg - θ_b), 这里不再
                     * 覆盖 virtual_input.leg_torque —— 腿摆和轮子是同一个状态
                     * 反馈。 */
                    /* 摆角硬约束: 35°~45° 软限, 超过 45° 不允许继续外推 */
                    {
                        const float sw_soft = 0.436332f; /* 25° */
                        const float sw_lim = 0.523599f;  /* 30° */
                        for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        {
                            float sw = chassis.estimator.joints.leg[i].swing;
                            float u2 = chassis.virtual_input.leg_torque[i];
                            float a = fabsf(sw);
                            float s = 1.0f;
                            if (a > sw_soft)
                            {
                                s = (sw_lim - a) / (sw_lim - sw_soft);
                                if (s < 0.0f) s = 0.0f;
                            }
                            if ((sw > 0.0f && u2 > 0.0f) ||
                                (sw < 0.0f && u2 < 0.0f))
                                chassis.virtual_input.leg_torque[i] = u2 * s;
                        }
                    }
                    /* 交接软接管 (接管后 1.2 s 内):
                     * 1) 前 1.2 s 腿矩权限从 ±2 N·m 线性放开到 ±12 N·m
                     *    (0~0.8 s 限 ±2, 0.8~1.2 s 线性到 ±12). 腿矩行的
                     *    pitch 增益 26.4, 交接 pitch 偏差 6~9° 会给出 3~6
                     *    N·m 腿矩, 反作用把 pitch 越压越偏; 先让轮子稳住
                     *    pitch, 腿矩后放。主上限 (±12) 本身不变。
                     * 2) 前 0.8 s 还限制输出变化率 (轮 0.05 / 腿 0.10
                     *    N·m/ms), 避免 LQR 一拍把轮矩从 +0.7 砸到 -3。 */
                    if (standup_handover.started)
                    {
                        float leg_lim;
                        if (handover_soft_cnt < 800U)
                            leg_lim = 2.0f;
                        else if (handover_soft_cnt < 1200U)
                            leg_lim = 2.0f + 10.0f *
                                (float)(handover_soft_cnt - 800U) / 400.0f;
                        else
                            leg_lim = 12.0f;
                        for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        {
                            if (chassis.virtual_input.leg_torque[i] > leg_lim)
                                chassis.virtual_input.leg_torque[i] = leg_lim;
                            if (chassis.virtual_input.leg_torque[i] < -leg_lim)
                                chassis.virtual_input.leg_torque[i] = -leg_lim;
                        }
                    }
                    if (standup_handover.started && handover_soft_cnt < 800U)
                    {
                        float in[4] = {chassis.virtual_input.wheel_torque[0],
                                       chassis.virtual_input.wheel_torque[1],
                                       chassis.virtual_input.leg_torque[0],
                                       chassis.virtual_input.leg_torque[1]};
                        const float rate[4] = {0.05f, 0.05f, 0.10f, 0.10f};
                        float step_ms = dt * 1000.0f;
                        for (i = 0; i < 4; i++)
                        {
                            float step = rate[i] * step_ms;
                            float d;
                            if (!handover_soft_init)
                            {
                                handover_soft_prev[i] = in[i];
                                continue;
                            }
                            d = in[i] - handover_soft_prev[i];
                            if (d > step)
                                in[i] = handover_soft_prev[i] + step;
                            else if (d < -step)
                                in[i] = handover_soft_prev[i] - step;
                            handover_soft_prev[i] = in[i];
                        }
                        handover_soft_init = 1U;
                        chassis.virtual_input.wheel_torque[0] = in[0];
                        chassis.virtual_input.wheel_torque[1] = in[1];
                        chassis.virtual_input.leg_torque[0] = in[2];
                        chassis.virtual_input.leg_torque[1] = in[3];
                    }
                    if (standup_handover.started && handover_soft_cnt < 1600U)
                        handover_soft_cnt++;
                    if (OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
                                        &chassis.virtual_input, chassis.wheel_motors,
                                        chassis.leg_motors, 1U) == 0)
                        safe = 0U;
                }
            }
        }
        else if (chassis.control_ready && !chassis_balance_arm &&
                 chassis.estimator.valid && !chassis_hard_stop &&
                 chassis.ctx.mode == CHASSIS_MODE_MATURE)
        {
            /* 驻车保持: MATURE 且未 arm。串联腿零力矩时会被自重慢慢撑开
             * (实测待机几十秒左腿 148mm/-5° -> 366mm/-35°, 翻过死点后
             * FAULT_DEAD 锁死, 再 arm 也起不来)。以进入时的实测腿长/摆角
             * 为目标轻力保持: 腿不会塌, 目标就是当前位姿, 也不会"上电自己动"。
             * 力限 ±30N (两腿共 60N < 车重, 不会把车顶离台架)。 */
            int i;
            if (!park_hold_init)
            {
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    park_hold_len[i] = chassis.estimator.joints.leg[i].length;
                    park_hold_swing[i] = chassis.estimator.joints.leg[i].swing;
                }
                park_push_cnt = 0U;
                park_hold_init = 1U;
            }
            else
            {
                /* 手动摆腿让位: 腿长偏差 >10mm 或摆角偏差 >2° 持续 0.2s
                 * (200 拍 @1kHz) 就认为操作手在推腿, 把目标重新锁存到当前
                 * 位姿。自重慢漂只有 ~5mm/s / ~1°/s, 0.2s 内远达不到阈值,
                 * 不会误触发; 人手推很容易超过。 */
                uint8_t pushed = 0U;
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    float de = fabsf(chassis.estimator.joints.leg[i].length
                                     - park_hold_len[i]);
                    float da = fabsf(chassis.estimator.joints.leg[i].swing
                                     - park_hold_swing[i]);
                    if (de > 0.010f || da > 0.0349f)
                        pushed = 1U;
                }
                if (pushed)
                {
                    if (park_push_cnt < 200U)
                        park_push_cnt++;
                }
                else if (park_push_cnt > 0U)
                {
                    park_push_cnt--;
                }
                if (park_push_cnt >= 200U)
                {
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        park_hold_len[i] = chassis.estimator.joints.leg[i].length;
                        park_hold_swing[i] = chassis.estimator.joints.leg[i].swing;
                        /* 误差突然归零, 清掉位置环积分, 避免残余力顶一下 */
                        chassis.leg_ctrl.pid[i].Iout = 0.0f;
                    }
                    park_push_cnt = 0U;
                }
            }
            chassis.leg_ctrl.gravity_scale = 0.0f;
            chassis.leg_ctrl.vel_ref = 0.0f;
            chassis.leg_ctrl.extend_assist = 0.0f;
            chassis.leg_ctrl.breakaway = 0.0f;
            chassis.leg_ctrl.damp = 120.0f;
            if ((tick % 2U) == 0U)
            {
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    LegLengthCtrl_Update(&chassis.leg_ctrl, i,
                                         &chassis.estimator.joints.leg[i],
                                         park_hold_len[i], 0.002f);
            }
            for (i = 0; i < CHASSIS_LEG_NUM; i++)
            {
                float f = chassis.leg_ctrl.force[i];
                if (f > 30.0f) f = 30.0f;
                if (f < -30.0f) f = -30.0f;
                chassis.leg_ctrl.force[i] = f;
            }
            {
                static ChassisVirtualInput_t u0;
                memset(&u0, 0, sizeof(u0));
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    float th = chassis.estimator.joints.leg[i].swing;
                    float thd = chassis.estimator.joints.leg[i].swing_dot;
                    float m;
                    if (!isfinite(th)) th = park_hold_swing[i];
                    if (!isfinite(thd)) thd = 0.0f;
                    m = 120.0f * (park_hold_swing[i] - th) - 6.0f * thd;
                    if (m > 10.0f) m = 10.0f;
                    if (m < -10.0f) m = -10.0f;
                    u0.leg_torque[i] = m;
                }
                if (OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
                                    &u0, chassis.wheel_motors, chassis.leg_motors,
                                    1U) == 0)
                    safe = 0U;
            }
        }
        /* 台架调试: 力矩(J/W) 或 腿长闭环(H) 激活时跳过 MotorSafeHold, 保持电机使能。 */
        {
            static uint32_t bench_last_seq;
            static uint32_t bench_t0;
            static uint32_t legtest_last_seq;
            static uint32_t legtest_t0;
            static uint32_t wheelspeed_last_seq;
            static uint32_t wheelspeed_t0;
            static uint32_t lqrtest_last_seq;
            static uint32_t lqrtest_t0;
            static uint32_t hiptest_last_seq;
            static uint32_t hiptest_t0;
            uint32_t lqrtest_tmo = chassis_lqrtest.timeout_ms;
            uint8_t lqrtest_active;
            uint32_t dbg_now = HAL_GetTick();
            uint32_t bench_tmo = chassis_bench.timeout_ms;
            uint32_t legtest_tmo = chassis_legtest.timeout_ms;
            uint32_t wheelspeed_tmo = chassis_wheelspeed.timeout_ms;
            uint32_t hiptest_tmo = chassis_hiptest.timeout_ms;
            uint8_t bench_active;
            uint8_t legtest_active;
            uint8_t wheelspeed_active;
            uint8_t hiptest_active;
            int i;

            if (!hiptest_pid_ready)
            {
                PID_Init_Config_s hip_cfg = {
                    .Kp = 20.0f,
                    .Ki = 8.0f,
                    .Kd = 0.3f,
                    .MaxOut = 15.0f,
                    .MaxOut_ = -15.0f,
                    .IntegralLimit = 8.0f,
                    /* 死区内 PID 库会把输出清零, 摆角环必须死区 0, 否则到位后腿会
                     * 掉出死区再被拉回, 形成 0.1° 左右的抖动 */
                    .DeadBand = 0.0f,
                    .Improve = PID_Integral_Limit,
                };
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    PIDInit(&hiptest_pid[i], &hip_cfg);
                {
                    PID_Init_Config_s su_cfg = {
                        /* 起身摆角环必须温和: 它的反作用直接压在车体上,
                         * 而起身阶段轮子不出力(防打滑), 没有东西抵消俯仰反作用。
                         * 实测 Kp=20 时 5° 摆角误差 -> 4.4N·m, 车体直接往前倒。 */
                        .Kp = 6.0f,
                        .Ki = 2.0f,
                        .Kd = 0.3f,
                        .MaxOut = 4.0f,
                        .MaxOut_ = -4.0f,
                        .IntegralLimit = 2.0f,
                        .DeadBand = 0.0f,
                        .Improve = PID_Integral_Limit,
                    };
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        PIDInit(&standup_pid[i], &su_cfg);
                }
                hiptest_pid_ready = 1U;
            }

            if (chassis_bench.magic == CHASSIS_BENCH_MAGIC &&
                chassis_bench.seq != bench_last_seq)
            {
                bench_last_seq = chassis_bench.seq;
                bench_t0 = dbg_now;
            }
            if (bench_tmo == 0U || bench_tmo > 1000U)
                bench_tmo = 200U;
            bench_active = (chassis_bench.magic == CHASSIS_BENCH_MAGIC &&
                            bench_last_seq != 0U &&
                            chassis.fsm.estop == 0U &&
                            (uint32_t)(dbg_now - bench_t0) < bench_tmo);

            if (chassis_legtest.magic == CHASSIS_LEGTEST_MAGIC &&
                chassis_legtest.seq != legtest_last_seq)
            {
                legtest_last_seq = chassis_legtest.seq;
                legtest_t0 = dbg_now;
            }
            /* timeout_ms==0 表示持续保持腿长, 直到急停(E,1)或再次发 H */
            if (legtest_tmo > 60000U)
                legtest_tmo = 1000U;
            legtest_active = (chassis_legtest.magic == CHASSIS_LEGTEST_MAGIC &&
                              legtest_last_seq != 0U &&
                              chassis.fsm.estop == 0U &&
                              (legtest_tmo == 0U ||
                               (uint32_t)(dbg_now - legtest_t0) < legtest_tmo));

            if (chassis_hiptest.magic == CHASSIS_HIPTEST_MAGIC &&
                chassis_hiptest.seq != hiptest_last_seq)
            {
                hiptest_last_seq = chassis_hiptest.seq;
                hiptest_t0 = dbg_now;
                /* 触发瞬间锁存实测腿长, 摆角环只转不改腿长 */
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    float l = chassis.estimator.joints.leg[i].length;
                    if (!isfinite(l) || l < 0.20f || l > 0.34f)
                        l = 0.330f;
                    if (l < LEG_KIN_LEN_MIN) l = LEG_KIN_LEN_MIN;
                    if (l > LEG_KIN_LEN_MAX) l = LEG_KIN_LEN_MAX;
                    hiptest_len_ref[i] = l;
                    hiptest_m_theta[i] = 0.0f;
                    PIDReset(&hiptest_pid[i]);
                }
            }
            if (hiptest_tmo == 0U || hiptest_tmo > 10000U)
                hiptest_tmo = 2000U;
            hiptest_active = (chassis_hiptest.magic == CHASSIS_HIPTEST_MAGIC &&
                              hiptest_last_seq != 0U &&
                              chassis.fsm.estop == 0U &&
                              chassis.raw.leg_online[0] && chassis.raw.leg_online[1] &&
                              chassis.raw.leg_online[2] && chassis.raw.leg_online[3] &&
                              (uint32_t)(dbg_now - hiptest_t0) < hiptest_tmo);

            if (chassis_wheelspeed.magic == CHASSIS_WHEELSPEED_MAGIC &&
                chassis_wheelspeed.seq != wheelspeed_last_seq)
            {
                wheelspeed_last_seq = chassis_wheelspeed.seq;
                wheelspeed_t0 = dbg_now;
            }
            if (chassis_lqrtest.magic == CHASSIS_LQRTEST_MAGIC &&
                chassis_lqrtest.seq != lqrtest_last_seq)
            {
                lqrtest_last_seq = chassis_lqrtest.seq;
                lqrtest_t0 = dbg_now;
            }
            if (lqrtest_tmo == 0U || lqrtest_tmo > 5000U)
                lqrtest_tmo = 2000U;
            lqrtest_active = (chassis_lqrtest.magic == CHASSIS_LQRTEST_MAGIC &&
                              lqrtest_last_seq != 0U &&
                              chassis.fsm.estop == 0U &&
                              (uint32_t)(dbg_now - lqrtest_t0) < lqrtest_tmo);

            if (wheelspeed_tmo == 0U || wheelspeed_tmo > 10000U)
                wheelspeed_tmo = 2000U;
            wheelspeed_active = (chassis_wheelspeed.magic == CHASSIS_WHEELSPEED_MAGIC &&
                                 wheelspeed_last_seq != 0U &&
                                 chassis.fsm.estop == 0U &&
                                 (uint32_t)(dbg_now - wheelspeed_t0) < wheelspeed_tmo);

            /* 摆角回中 (实车可达的大摆角/过死点状态):
             * 腿长力置 0, 只用摆角 PD 把腿从当前角度摆回 0°。腿回到有效区
             * (|摆角|<0.7rad 且腿长在 0.13~0.32) 后自动退出。
             * 必须同时满足: 已 arm + 4 腿反馈在线。否则上电(未 arm/关节未上电)
             * 时会拿 RAM 里上一轮的过死点假状态去驱动关节(DMMotorEnable),
             * 表现就是"上电关节自己动"。 */
            if (swing_recover && chassis_balance_arm &&
                chassis.fsm.estop == 0U &&
                chassis.raw.leg_online[0] && chassis.raw.leg_online[1] &&
                chassis.raw.leg_online[2] && chassis.raw.leg_online[3] &&
                !bench_active && !legtest_active && !wheelspeed_active)
            {
                static ChassisVirtualInput_t u0;
                memset(&u0, 0, sizeof(u0));
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                {
                    float th = chassis.estimator.joints.leg[i].swing;
                    float thd = chassis.estimator.joints.leg[i].swing_dot;
                    float m;
                    if (!isfinite(th)) th = 0.0f;
                    if (!isfinite(thd)) thd = 0.0f;
                    m = 150.0f * (0.0f - th) - 4.0f * thd;
                    if (m > 12.0f) m = 12.0f;
                    if (m < -12.0f) m = -12.0f;
                    u0.leg_torque[i] = m;
                }
                chassis.leg_ctrl.force[0] = 0.0f;
                chassis.leg_ctrl.force[1] = 0.0f;
                (void)OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl,
                                      &u0, chassis.wheel_motors, chassis.leg_motors, 1U);
                safe = 0U;
            }

            if (safe && !bench_active && !legtest_active && !wheelspeed_active &&
                !hiptest_active)
                MotorSafeHold();

            if (bench_active)
            {
                for (i = 0; i < 2; i++)
                {
                    float tq = chassis_bench.wheel[i];
                    if (chassis.wheel_motors[i] != NULL && isfinite(tq) && tq != 0.0f)
                    {
                        if (tq > 2.0f) tq = 2.0f;
                        if (tq < -2.0f) tq = -2.0f;
                        DJIMotorSetTorque(chassis.wheel_motors[i], tq);
                    }
                }
                for (i = 0; i < 4; i++)
                {
                    float tq = chassis_bench.leg[i];
                    DMMotorInstance *m = chassis.leg_motors[i];
                    if (m != NULL && isfinite(tq) && tq != 0.0f)
                    {
                        if (tq > 10.0f) tq = 10.0f;
                        if (tq < -10.0f) tq = -10.0f;
                        m->motor_settings.outer_loop_type = OPEN_LOOP;
                        m->motor_settings.close_loop_type = OPEN_LOOP;
                        DMMotorSetRef(m, tq);
                        DMMotorEnable(m);
                    }
                }
            }

            if (legtest_active && !hiptest_active)
            {
                /* 腿长闭环: LegLengthCtrl -> F_l -> OutputMap(J^T/A^T) -> DM 力矩,
                 * 轮子禁用(wheel_torque=0)。架空时去掉重力前馈, 否则 80N 支撑力
                 * 会把腿顶到最大/摆动。
                 * DM 反馈/控制为 500Hz(2ms), 腿长 PID 必须同频, 否则 D 项在
                 * 两次相同测量值之间跳变引起高频振荡。 */
                static ChassisVirtualInput_t u;
                {
                    /* 前馈受总开关控制, 且带过冲保护:
                     * 按两腿"平均超参考量"统一衰减, 左右用同一个系数 —— 若按单腿
                     * 各自衰减, 两腿超量不同会导致左右推力不等, 车体侧偏。
                     * 超过参考 0~25mm 时前馈线性从 1 降到 0, 防止顶过。 */
                    float ff = chassis_gravity_ff_scale;
                    float over = 0.0f;
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                        over += chassis.estimator.joints.leg[i].length -
                                chassis_legtest.leg_len[i];
                    over *= 0.5f;
                    if (over > 0.0f)
                    {
                        float sc = 1.0f - over / 0.025f;
                        if (sc < 0.0f) sc = 0.0f;
                        ff *= sc;
                    }
                    if (ff < 0.0f) ff = 0.0f;
                    chassis.leg_ctrl.gravity_scale = ff;
                }
                if ((tick % 2U) == 0U)
                {
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        LegLengthCtrl_Update(&chassis.leg_ctrl, i,
                                             &chassis.estimator.joints.leg[i],
                                             chassis_legtest.leg_len[i], 0.002f);
                    }
                }
                memset(&u, 0, sizeof(u));
                OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl, &u,
                                chassis.wheel_motors, chassis.leg_motors, 1U);
            }
            else if (!hiptest_active)
            {
                chassis.leg_ctrl.gravity_scale = chassis_gravity_ff_scale;
            }

            if (hiptest_active)
            {
                /* 髋关节(摆角)闭环: 锁存腿长由 LegLengthCtrl 保持, 摆角 PID
                 * 输出 M_theta, 两者合成 [F_l, M_theta] 经 J^T 下发。
                 * 竖直 = 0°, 正 = 腿向后摆 (PDF 8.1)。
                 * 正 M_theta = 向后摆, 与估计器一致 (之前"动反了"是重力前馈顶腿, 非方向)。 */
                static ChassisVirtualInput_t u;
                /* 重力前馈必须开: 车体压在腿上时需要 ~80N 支撑力。若关掉(原为
                 * 架空测试设计), 摆角力矩经雅可比耦合会把腿顶出去 —— 实测
                 * hiptest 下腿长 0.7s 内从 136mm 冲到 310mm。 */
                chassis.leg_ctrl.gravity_scale = chassis_gravity_ff_scale;
                memset(&u, 0, sizeof(u));
                if ((tick % 2U) == 0U)
                {
                    for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    {
                        float err, l, scale;
                        LegLengthCtrl_Update(&chassis.leg_ctrl, i,
                                             &chassis.estimator.joints.leg[i],
                                             hiptest_len_ref[i], 0.002f);
                        err = chassis_hiptest.swing_deg[i] * DEG2RAD -
                              chassis.estimator.joints.leg[i].swing;
                        while (err > 3.14159265f) err -= 6.28318531f;
                        while (err < -3.14159265f) err += 6.28318531f;

                        /* 腿长拟合范围(167~330)交给腿长环拉回, 不在摆角这里误杀;
                         * 只有超出机械安全范围(150/350mm)才关摆角力矩, 防止到机构
                         * 硬限位后雅可比奇异导致振荡 */
                        l = chassis.estimator.joints.leg[i].length;
                        scale = (l > 0.150f && l < 0.350f) ? 1.0f : 0.0f;

                        {
                            /* 库仑摩擦前馈: 静态摩擦大, 纯 P/I 会造成爬行/两段式转动。
                             * 按误差方向加一个固定力矩, 误差进入死区后撤掉。 */
                            float swing = chassis.estimator.joints.leg[i].swing;
                            float m_leg = (i == LEG_SIDE_LEFT) ? MODEL_M_LEG_L
                                                               : MODEL_M_LEG_R;
                            float m_theta =
                                PIDCalculateWithDt(&hiptest_pid[i], 0.0f, err, 0.002f);

                            /* 腿悬空时的自重重力补偿 (台架与辨识条件一致):
                             * τ_g = -(m_leg·l_b + m_wheel·l)·g·sinθ, 前馈取反抵消 */
                            m_theta += (m_leg * LegGeometry_Lb(l) + MODEL_M_WHEEL * l) *
                                       9.81f * sinf(swing);

                            if (err > 0.01f)
                                m_theta += 1.5f;
                            else if (err < -0.01f)
                                m_theta -= 1.5f;
                            if (m_theta > 6.0f) m_theta = 6.0f;
                            if (m_theta < -6.0f) m_theta = -6.0f;
                            hiptest_m_theta[i] = m_theta * scale;
                        }
                    }
                }
                /* 500Hz 计算, 1kHz 下发: 奇数拍保持上一拍力矩, 避免通断抖动 */
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    u.leg_torque[i] = hiptest_m_theta[i];
                OutputMap_Apply(&chassis.estimator.joints, &chassis.leg_ctrl, &u,
                                chassis.wheel_motors, chassis.leg_motors, 1U);
            }

            if (lqrtest_active)
            {
                /* 台架 LQR 方向测试: 只计算, 不下发力矩 (电机保持安全停), 结果看
                 * chassis.balance.u[4] 或 VOFA 第 23~26 通道。 */
                static ChassisVirtualInput_t u;
                static float leg_len[CHASSIS_LEG_NUM];
                for (i = 0; i < CHASSIS_LEG_NUM; i++)
                    leg_len[i] = chassis.estimator.joints.leg[i].length;

                chassis.ctx.ref.pitch = chassis_lqrtest.pitch_ref_deg * 0.017453292519943295f;
                chassis.ctx.ref.pitch_dot = 0.0f;
                /* 摆角参考按 PDF 约定: 腿竖直时为 0°。 */
                chassis.ctx.ref.leg_swing[0] = chassis_lqrtest.swing_ref_deg * 0.017453292519943295f;
                chassis.ctx.ref.leg_swing[1] = chassis_lqrtest.swing_ref_deg * 0.017453292519943295f;
                chassis.ctx.ref.leg_swing_dot[0] = 0.0f;
                chassis.ctx.ref.leg_swing_dot[1] = 0.0f;
                chassis.ctx.ref.speed_ref = 0.0f;
                chassis.ctx.ref.position_ref = chassis.ctx.state.s;
                chassis.ctx.ref.gain_mask = 0x3FFU;
                BalanceControl_SetIntegralEnabled(&chassis.balance, 0U);
                (void)BalanceControl_Update(&chassis.balance, &chassis.ctx.state,
                                            &chassis.ctx.ref, leg_len, &u);
            }

            if (wheelspeed_active)
            {
                /* 轮子速度环: 走 DJI 内部 speed_PID (100Hz 抽帧), 单位输出轴 rad/s。
                 * 力矩环 1kHz 跟踪速度环保持的力矩指令。 */
                for (i = 0; i < 2; i++)
                {
                    if (chassis.wheel_motors[i] != NULL)
                    {
                        float spd = chassis_wheelspeed.speed[i];
                        if (spd > 45.0f) spd = 45.0f;
                        if (spd < -45.0f) spd = -45.0f;
                        DJIMotorSetRef(chassis.wheel_motors[i], spd);
                        DJIMotorEnable(chassis.wheel_motors[i]);
                    }
                }
            }
        }
    }

    /* 1kHz 轮速峰峰值统计 (100ms 窗口), 用于判断真实速度纹波 */
    for (int wi = 0; wi < CHASSIS_WHEEL_NUM; wi++)
    {
        if (chassis.wheel_motors[wi] != NULL)
        {
            float ratio = DJIMotorOutputReductionRatio(chassis.wheel_motors[wi]);
            float spd = chassis.wheel_motors[wi]->measure.speed_aps *
                        0.017453292519943295f / (ratio > 1.0e-3f ? ratio : 1.0f);
            if (spd < wheel_spd_min[wi]) wheel_spd_min[wi] = spd;
            if (spd > wheel_spd_max[wi]) wheel_spd_max[wi] = spd;
        }
    }
    if ((tick % 100U) == 0U)
    {
        for (int wi = 0; wi < CHASSIS_WHEEL_NUM; wi++)
        {
            wheel_ripple[wi] = (wheel_spd_min[wi] < 1.0e8f && wheel_spd_max[wi] > -1.0e8f)
                               ? (wheel_spd_max[wi] - wheel_spd_min[wi]) : 0.0f;
            wheel_spd_min[wi] = 1.0e9f;
            wheel_spd_max[wi] = -1.0e9f;
        }
    }

    /* 100 Hz: 超电/UI/反馈 */
    if ((tick % 10U) == 0U)
    {
        if (chassis.supercap)
        {
            uint16_t target = 45;
            if (chassis.referee)
                target = (uint16_t)chassis.referee->GameRobotState.chassis_power_limit;
            chassis.supercap->TX_Temp.power_target_w = target;
            /* 超电不在线时不要发 0x2C8: 没人 ACK 会把 CAN3 打进 bus-off,
             * 反过来连累同总线的 DM-IMU */
            if (get_supercap_online_state())
                SuperCapSend(chassis.supercap);
        }

        for (uint8_t i = 0; i < HUBS_NUMBER; i++)
        {
            if (chassis.wheel_motors[i])
            {
                chassis.feedback.motor_speed[i] =
                    chassis.wheel_motors[i]->measure.speed_aps / 6.0f;
                chassis.feedback.motor_current[i] =
                    chassis.wheel_motors[i]->measure.real_current;
            }
        }
        chassis.feedback.real_wz = chassis.ctx.state.phi_dot;
        chassis.feedback.chassis_power_limit = 90;
        if (chassis.pub)
            PubPushMessage(chassis.pub, (void *)&chassis.feedback);
        UpdateUIData();
#if defined(CHASSIS_BOARD) || defined(ONE_BOARD)
        VisionSend();
#endif
    }

    /* 连续录波 (环形, 1 kHz, 最近 2 s, DTCM): armed 且未冻结时记录。
     * 失能/故障/摔倒趋势出现时立即冻结, 保留故障前最后 2 秒, 避免读数
     * 晚到被后续数据覆盖 (上次摔倒瞬间就是这样丢的)。重新 arm 时解冻。
     * 通道: θb,θbd,θL,θR,lenL,lenR,FL,FR,τid1..4,s_dot,u_wheel0 */
    if (chassis_balance_arm)
    {
        if (!dbg_log_frozen)
        {
            uint8_t freeze = 0U;
            if (!chassis.estimator.valid || chassis_hard_stop || chassis.fsm.estop)
                freeze = 1U;
            if (chassis.detect.fault >= FAULT_DANGEROUS)
                freeze = 1U;
            if (isfinite(chassis.ctx.state.theta_b) &&
                fabsf(chassis.ctx.state.theta_b) > 0.50f)
                freeze = 1U;
            if (isfinite(chassis.ctx.state.s_dot) &&
                fabsf(chassis.ctx.state.s_dot) > 1.00f)
                freeze = 1U;
            if (isfinite(chassis.ctx.state.theta_b_dot) &&
                fabsf(chassis.ctx.state.theta_b_dot) > 3.0f)
                freeze = 1U;
            if (freeze)
                dbg_log_frozen = 1U;
        }
        if (!dbg_log_frozen)
        {
            uint32_t k = dbg_log_n++ % DBG_LOG_N;
            dbg_log[0][k] = chassis.ctx.state.theta_b;
            dbg_log[1][k] = chassis.ctx.state.theta_b_dot;
            dbg_log[2][k] = chassis.ctx.state.theta_l[0];
            dbg_log[3][k] = chassis.ctx.state.theta_l[1];
            dbg_log[4][k] = chassis.estimator.joints.leg[0].length;
            dbg_log[5][k] = chassis.estimator.joints.leg[1].length;
            dbg_log[6][k] = chassis.leg_ctrl.force[0];
            dbg_log[7][k] = chassis.leg_ctrl.force[1];
            dbg_log[8][k] = (float)chassis.raw.tau_id[0];
            dbg_log[9][k] = (float)chassis.raw.tau_id[1];
            dbg_log[10][k] = (float)chassis.raw.tau_id[2];
            dbg_log[11][k] = (float)chassis.raw.tau_id[3];
            dbg_log[12][k] = chassis.ctx.state.s_dot;
            dbg_log[13][k] = chassis.wheel_motors[0]
                ? chassis.wheel_motors[0]->torque_ref_nm * WHEEL_DIR_SIGN_LEFT
                : 0.0f;
            dbg_log[14][k] = chassis.wheel_motors[1]
                ? chassis.wheel_motors[1]->torque_ref_nm * WHEEL_DIR_SIGN_RIGHT
                : 0.0f;
            dbg_log[15][k] = chassis.ctx.state.phi_dot;
            dbg_log[16][k] = chassis.raw.wheel_omega[0] *
                             WHEEL_DIR_SIGN_LEFT * MODEL_R_WHEEL;
            dbg_log[17][k] = chassis.raw.wheel_omega[1] *
                             WHEEL_DIR_SIGN_RIGHT * MODEL_R_WHEEL;
            dbg_log[18][k] = chassis.estimator.support.force[0];
            dbg_log[19][k] = chassis.estimator.support.force[1];
        }
    }

    tick++;
}
