/**
 * @file chassis_def.h
 * @brief 底盘控制公共定义：模式、故障等级、十维状态、四维虚拟输入、参考量、传感器快照
 *
 * 对应文档: 《串联腿机器人建模与控制开源文档》
 *   - 状态/输入定义见 3.1
 *   - 状态机模式见 13.2 / 13.11
 *   - 异常等级见 11.2
 *
 * 说明: 本文件放数据结构、枚举, 以及从 chassis.c 移入的控制参数宏
 *       (2026-12-10 整理: 全部用 #ifndef 守卫, 可 -D 覆盖; 固件端参数
 *       仍以 chassis_config.h 的系统级配置为主). 所有子模块通过
 *       ChassisCtx_t 共享同一份上下文。
 */
#ifndef CHASSIS_DEF_H
#define CHASSIS_DEF_H

#include <stdint.h>

#define CHASSIS_STATE_DIM   10   /* [s, s_dot, phi, phi_dot, th_l, th_l_dot, th_r, th_r_dot, th_b, th_b_dot] */
#define CHASSIS_INPUT_DIM   4    /* [T_wl, T_wr, T_bl, T_br] */
#define CHASSIS_LEG_NUM     2
#define CHASSIS_WHEEL_NUM   2

/* 控制模式 (文档 13 第三层子状态机) */
typedef enum
{
    CHASSIS_MODE_DEAD = 0,     /* 无供电/故障: 输出全零 */
    CHASSIS_MODE_RESURRECTION, /* 上电但尚未就绪 */
    CHASSIS_MODE_MATURE,       /* 稳态平衡 */
    CHASSIS_MODE_RECOVERY,     /* 倒地恢复 */
    CHASSIS_MODE_JUMP,         /* 主动跳跃 */
    CHASSIS_MODE_FLIGHT,       /* 被动腾空 */
    CHASSIS_MODE_STEP,         /* 上台阶 (Onestep/Twostep) */
    CHASSIS_MODE_ZERO_FORCE,   /* 遥控 ZERO_FORCE 硬停: 零输出, 不等同故障/急停 DEAD */
} ChassisMode_e;

/* 工作模式 (文档 13.11, 与主控制模式正交) */
#ifndef CHASSIS_WORK_MODE_ENUM_DEFINED
#define CHASSIS_WORK_MODE_ENUM_DEFINED
typedef enum __attribute__((packed))
{
    CHASSIS_WORK_DEPART = 0, /* 底盘航向独立, 绝对航向 */
    CHASSIS_WORK_FOLLOW,     /* 跟随云台 */
    CHASSIS_WORK_GYRO,       /* 小陀螺, 绝对航向 */
} ChassisWorkMode_e;
#endif

/* 上台阶类型 */
typedef enum
{
    CHASSIS_STEP_ONESTEP = 0,
    CHASSIS_STEP_TWOSTEP,
} ChassisStepType_e;

/* 异常等级 (文档 11.2) */
typedef enum
{
    FAULT_ALL_STABLE = 0,
    FAULT_WARN,
    FAULT_DANGEROUS,
    FAULT_DEAD,
    FAULT_OVER_TURN,
    FAULT_FALLEN,    /* 有限且可恢复的倒姿；进入 Recovery，不等同电气/传感硬故障 */
} FaultLevel_e;

/* 十维状态 X = [s, s_dot, phi, phi_dot, theta_ll, theta_ll_dot, theta_lr, theta_lr_dot, theta_b, theta_b_dot] */
typedef struct
{
    float s;            /* 底盘位移 m */
    float s_dot;        /* 底盘速度 m/s */
    float phi;          /* 航向角 rad */
    float phi_dot;      /* 航向角速度 rad/s */
    float theta_l[CHASSIS_LEG_NUM];     /* 左/右虚拟腿摆角 rad */
    float theta_l_dot[CHASSIS_LEG_NUM]; /* 左/右虚拟腿摆角速度 rad/s */
    float theta_b;      /* 机体俯仰角 rad */
    float theta_b_dot;  /* 机体俯仰角速度 rad/s */
} ChassisState_t;

/* 四维虚拟输入 U = [T_wl, T_wr, T_bl, T_br] */
typedef struct
{
    float wheel_torque[CHASSIS_WHEEL_NUM]; /* 左右轮力矩 N·m */
    float leg_torque[CHASSIS_LEG_NUM];     /* 左右虚拟腿摆矩 N·m */
} ChassisVirtualInput_t;

/* 控制参考 */
typedef struct
{
    float position_ref;                  /* s 参考 m */
    float leg_len[CHASSIS_LEG_NUM];      /* 腿长参考 m */
    float leg_len_dot[CHASSIS_LEG_NUM];  /* 腿长速度参考 m/s */
    float leg_swing[CHASSIS_LEG_NUM];    /* 摆角参考 rad */
    float leg_swing_dot[CHASSIS_LEG_NUM];/* 摆角速度参考 rad/s */
    float pitch;                         /* 俯仰参考 rad */
    float pitch_dot;                     /* 俯仰角速度参考 rad/s */
    float speed_ref;                     /* 纵向速度参考 m/s */
    float yaw_ref;                       /* 航向参考 rad */
    float yaw_rate_ref;                  /* 航向角速度参考 rad/s */
    uint16_t gain_mask;                  /* LQR 增益掩码, 按十维状态位排列 */
} ChassisRef_t;

/* 原始运动命令与控制参考分开；只由参考层整形、积分后写入 ref。 */
typedef struct
{
    float speed;      /* 前进为正, m/s */
    float yaw_rate;   /* rad/s */
} ChassisMotionCommand_t;

/* 传感器快照 (估计层输入) */
typedef struct
{
    /* 腿部执行器反馈 */
    float leg_len[CHASSIS_LEG_NUM];       /* 虚拟腿长 m (由五连杆解算) */
    float leg_swing[CHASSIS_LEG_NUM];     /* 虚拟腿摆角 rad */
    float leg_len_dot[CHASSIS_LEG_NUM];   /* 腿长速度 m/s */
    float leg_swing_dot[CHASSIS_LEG_NUM]; /* 摆角速度 rad/s */
    float joint_torque[CHASSIS_LEG_NUM][2]; /* 每腿 2 个关节力矩 N·m */

    /* 轮毂反馈 */
    float wheel_speed[CHASSIS_WHEEL_NUM];  /* 轮速 (输出轴) */
    float wheel_current[CHASSIS_WHEEL_NUM];/* 轮力矩电流计数 */

    /* IMU (主/备) */
    float roll, pitch, yaw;      /* rad */
    float gyro[3];               /* rad/s */
    float accel[3];              /* m/s^2 (机体系) */
    uint8_t imu_valid;

    /* 超电/功率 */
    float bus_voltage;           /* V */
    float supercap_energy_pct;   /* 0-100 */
    float referee_power_limit;   /* W */
    uint8_t supercap_ready;

    /* 测距 */
    float distance[2];           /* m */
    uint8_t distance_valid;
} ChassisSensor_t;

/* 检测层输出 (供状态机与参考层使用) */
typedef struct
{
    uint8_t on_ground[CHASSIS_LEG_NUM];
    uint8_t liftoff;             /* KNN 离地置信度 >= 阈值 (模型未训练时恒 0) */
    FaultLevel_e fault;
    uint8_t need_flight;
    uint8_t need_jump;
    uint8_t need_step;
    ChassisStepType_e step_type;
    uint8_t cross_bank[CHASSIS_LEG_NUM];
    uint8_t cross_bank_grace;    /* 过坎动作结束后的短时姿态保护窗口 */
    uint8_t jump_allowed;
    uint8_t step_allowed;
    float ltr;                   /* 左右支持力比, 防翻用 */
} ChassisDetect_t;

/* 全局上下文: 各子模块共享, 禁止在 1kHz 路径动态分配 */
typedef struct
{
    ChassisState_t state;
    ChassisVirtualInput_t input;
    ChassisRef_t ref;
    ChassisSensor_t sensor;
    ChassisDetect_t detect;

    ChassisMode_e mode;
    ChassisMode_e last_mode;
    ChassisMode_e last_last_mode;
    ChassisWorkMode_e work_mode;

    uint32_t tick;       /* 控制节拍计数 */
    ChassisMotionCommand_t command;
} ChassisCtx_t;


/* =====================================================================
 * 控制参数宏 (2026-12-10 从 chassis.c 移入)
 * 全部用 #ifndef 守卫, 可用 -D 在编译期覆盖.
 * ===================================================================== */

#ifndef DEG2RAD
#define DEG2RAD 0.017453292519943295f
#endif
#ifndef DETECT_PERIOD
#define DETECT_PERIOD 5U /* 1 kHz / 5 = 200 Hz */
#endif
#ifndef CHASSIS_POWER_LIMIT_ENABLE
/* 功率限制总开关: 当前阶段先关闭, 不按功率模型对速度指令降额。
 * 后续完成实车功率辨识并接入 RK3568 POWER_MODEL 后再置 1。 */
#define CHASSIS_POWER_LIMIT_ENABLE 0
#endif
#ifndef CHASSIS_MPC_FORCE_ENABLE
/* MPC 力输出接入开关: 无有效/超时 MPC 帧时自动退化回现有腿长环。
 * 当前尚未接入 RS485 解析代码, 默认 active=0, 行为与原来腿长环完全一致。 */
#define CHASSIS_MPC_FORCE_ENABLE 1
#endif

/* 控制输出总开关: 0=禁止底盘闭环输出; 1=允许输出。
 * MATURE 起身/LQR 还需 chassis_balance_arm; 调试驻车保持由 CHASSIS_DEBUG_ENABLE
 * 单独控制, 未 arm 时也可能输出小腿部保持力矩。 */
#ifndef CHASSIS_CONTROL_ENABLE
#define CHASSIS_CONTROL_ENABLE 1
#endif
/* LQR 开关: 0 = 只做腿长 200mm + 摆角 0° 保持(调试), 1 = 完成后交给 LQR */
#ifndef CHASSIS_LQR_ENABLE
#define CHASSIS_LQR_ENABLE 1
#endif
/* PDF 11 DrawBack: lmin = 0.10 m, 退出条件 |l - lmin| < 0.05 m。
 * 当前运动学及 LQR 调度覆盖 0.100~0.330 m；恢复收腿目标另取
 * LEG_DRAW_MIN=0.115 m，给最低位留余量。退出判据仍用 PDF 的
 * lmin=0.10 (即腿长 < 0.15 m 即满足)，两者不混用。 */
#ifndef LEG_LMIN_PDF
#define LEG_LMIN_PDF 0.100f   /* PDF 的 lmin, 仅用于退出判据 */
#endif
#ifndef LEG_DRAW_MIN
/* 收腿的"目标"取 0.115 m: 实车机械能到约 0.100 m, 留 15 mm 余量避免顶到
 * 机械限位。倒地恢复 DrawBack 与上台阶 Motion2 的最终目标都用这个值;
 * 模型/运动学下限仍是 LEG_KIN_LEN_MIN = 0.100。 */
#define LEG_DRAW_MIN 0.115f
#endif
/* 站稳后抬升到的正常工作腿长 (K 表 150~300mm 区间内, 取中间偏下最稳) */
#ifndef LQR_WHEEL_TORQUE_MAX
#define LQR_WHEEL_TORQUE_MAX 3.0f  /* 轮矩上限 3 N·m */
#endif

#ifndef LEG_NOMINAL
#define LEG_NOMINAL 0.185f   /* 平衡腿长: 重心更低, 减小晃动 */
#endif
/* 稳定后伸腿速率 (m/s) */
#ifndef LEG_RAISE_RATE
#define LEG_RAISE_RATE STANDUP_HANDOVER_RISE_MPS
#endif
/* 遥控 LS 手动腿长目标在底盘侧的限速 (m/s): 云台板只下发目标, 底盘自行
 * 限制追踪速度, 最大/最小腿长切换不会突跳。0.08 m/s ≈ 全程 3 s。 */
#ifndef MANUAL_LEG_TRACK_RATE
#define MANUAL_LEG_TRACK_RATE 0.15f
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
/* 起身抬升阶段的目标是竖直投影高度 h = l·cosθ = 190 mm。
 * 190 mm 是当前固件目标高度，不等于腿长目标。达到平均腿长 178 mm 且
 * 双腿承重等条件满足后即可交给 LQR，LQR 接管期间继续把 h 平滑升到目标。 */
#ifndef STANDUP_H_TARGET
#define STANDUP_H_TARGET STANDUP_HANDOVER_HEIGHT_M
#endif
/* 摆正 (ALIGN) 阶段摆角 PD: 台架上腿是悬空的, ±6N·m/120 增益会把几度的
 * 初始误差直接打满, 腿在几十毫秒内甩过 0° 冲过 45° 触发致命判据。
 * 默认与 HEAD 一致 (Kp=120, Kd=6, 限幅 ±6N·m, 静摩擦前馈 2.5N·m)。 */
#ifndef STANDUP_ALIGN_KP
#define STANDUP_ALIGN_KP 120.0f
#endif
#ifndef STANDUP_ALIGN_KD
#define STANDUP_ALIGN_KD 6.0f
#endif
#ifndef STANDUP_ALIGN_MAX
#define STANDUP_ALIGN_MAX 6.0f
#endif
#ifndef STANDUP_ALIGN_STICTION
#define STANDUP_ALIGN_STICTION 2.5f
#endif

/* 台架分步测试: 1=只做"摆腿到 0°"(保持入口高度、轮子不出力、不伸腿),
 * 0=完整起身。调通摆角后再切回 0 测伸腿。 */
#ifndef STANDUP_SWING_ONLY
#define STANDUP_SWING_ONLY 0   /* 0=完整起身(摆腿->伸腿->LQR), 台架对照 HEAD 用 */
#endif
/* 摆正阶段左右对称门 (2026-12-08 加入, 不在台架基线 HEAD 里):
 * 1 = 还要求两腿摆角差 <=2°、腿长差 <=10mm, 并把两腿收到共同竖直高度;
 * 0 = 恢复 HEAD 行为: 每条腿各自摆到竖直 (|θ|<5.7°)、腿长差只由自身 PID 管,
 *     满足即进入抬升。台架对照老代码时用 0。 */
#ifndef CHASSIS_STANDUP_SYMMETRY_GATE
#define CHASSIS_STANDUP_SYMMETRY_GATE 0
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
/* 抬升阶段滚动阻尼 (2026-12-09): 车轮在地面自由滚动会把车前后带跑,
 * 两腿负载来回转移 -> 交替切力/腿长差. 用实测轮速共模做小阻尼把车钉住.
 * 死区 0.05 m/s, 增益 1.5 N·m/(m/s), 并入每轮限幅. */
#ifndef STANDUP_ROLL_DAMP_K
#define STANDUP_ROLL_DAMP_K 1.5f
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
/* 起身过程水平速度硬门限 (m/s): 车体速度估计超过此值时请求锁存失能。
 * 当前值为 0.70 m/s。该保护只有 STANDUP_SPEED_GUARD 非零时才生效。 */
#ifndef STANDUP_SPEED_STOP
#define STANDUP_SPEED_STOP 0.70f
#endif
/* 轮速绝对兜底: 即使车体速度估计没跟上, 轮子空转到这个速度也必须停 */
#ifndef STANDUP_SPEED_WHEEL_STOP
#define STANDUP_SPEED_WHEEL_STOP 1.20f
#endif
/* 起身/LQR 阶段速度硬停总开关: 默认关闭，速度门限和轮速兜底均不生效。 */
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

/* 固定静态摆角偏置 (rad): 补偿实车重心/摩擦造成的恒定前向蠕动。
 * 0 = 只用模型 theta_static (h=0.19m 时约 -0.6°)。
 * 标定方法: 空载原地上电, LQR 稳住后若持续向前蠕, 把该值往负方向加;
 * 若向后蠕则往正方向加。每 0.01 rad 约对应质心前移 ~1.2mm (dCOG/dθ≈0.12m/rad)。
 * 编译期常量, 不作为 RAM 在线参数。 */
#ifndef LQR_STATIC_SWING_BIAS
#define LQR_STATIC_SWING_BIAS (-0.07f) /* 高速段平衡点: 仿真偏置扫描 0->+0.56m/s, -0.07 附近收住; 实车按注释再微调 */
#endif

/* 位置反馈误差包络；增大速度权重时需同时验证大位移回归能力。 */
#ifndef LQR_POSITION_ERROR_LIMIT
#define LQR_POSITION_ERROR_LIMIT 0.30f
#endif
/* 正常速度轨迹的加加速度上限，保护降额仍有更高优先级。 */
/* 台架调试: tau 遥测通道改为上报四个 DM 的实际电机角 (rad), 用于
 * 直接锁真实电机角. 正常使用时应改回 0. */
#ifndef BENCH_TELEMETRY_MOTOR_ANGLE
#define BENCH_TELEMETRY_MOTOR_ANGLE 1
#endif

#ifndef CHASSIS_SPEED_JERK_MAX
#define CHASSIS_SPEED_JERK_MAX 3.0f /* m/s^3 */
#endif
/* 俯仰参考小步偏置 (2026-12-08): 实车稳态低头 ~0.10 rad, pitch 参考 0 让
 * 俯仰项一直往前推. 先小步 -0.01 rad 验证方向; 不够再 -0.02. */
#ifndef LQR_STATIC_PITCH_BIAS
#define LQR_STATIC_PITCH_BIAS (-0.01f)
#endif
/* 速度-摆角参考 (2026-12-09, 按用户描述实现):
 * 车比参考速度快时, 把摆角参考往负方向压 (后仰), 轮子维持平衡时往后滚,
 * 从而减速; 反之慢时摆角参考往正, 车会前倾加速. 对应
 * "前进时腿不能给前倾趋势, 要摆角为负让他后仰".
 * 摆角参考 = 静态参考 - K*(s_dot - speed_ref). 不是取反 K 的列, 是改 LQR
 * 跟踪的摆角参考 (K 表保持辨识结果不变). 直接叠加, 不经过 0.15 rad/s 的
 * 静态参考限速, 保证减速时摆角能及时跟上. */
#ifndef LQR_SPEED_LEAN_GAIN
#define LQR_SPEED_LEAN_GAIN (0.08f)   /* rad per m/s */
#endif
#ifndef LQR_SPEED_LEAN_MAX
#define LQR_SPEED_LEAN_MAX (0.10f)    /* rad, ~5.7° */
#endif
/* 交接后速度误差钳位的连续释放 (P0, 2026-12-08):
 * 原来 alpha=1 时 speed_err_limit 从 0.12 一拍切到 1.0, 速度项内部跳变
 * 约 10.8*(s_dot-0.12) ≈ 9 N·m (s_dot=0.96 时), 与"交接结束开始刹车"吻合.
 * 改成随 alpha 从 MIN 线性释放到 TARGET, 不再有阶跃.
 *
 * 2026-12-09 audit: TARGET=0.30 把速度反馈钳死在 -3.22 N·m, 速度从 0.8
 * 涨到 1.9 反馈不再增强; 同期俯仰项随低头从 +3.66 涨到 +5.17, 把积分制动
 * 盖过. 这里恢复 TARGET=1.0, 让速度反馈随误差重新增强 (被轮矩 ±3 兜底).
 * 恢复后靠 BalancePitchTorqueLimit 在低头时平滑放开刹车, 避免回到之前
 * 满额刹车压出 -14° 低头的问题. 这只是恢复反馈能力, 不是"已解决前冲". */
#ifndef LQR_SPEED_ERR_MIN
#define LQR_SPEED_ERR_MIN 0.12f
#endif
#ifndef LQR_SPEED_ERR_TARGET
#define LQR_SPEED_ERR_TARGET 1.0f
#endif
/* 静态配平慢积分 (论文 15.3): 只在零速/慢速时把位置误差积分进摆角偏置.
 * 仿真/说明: 向前蠕 (s>ref) -> serr<0 -> theta_trim 往负走, 与前冲需要
 * 负偏置的方向一致. 积分限幅 ±5°, 防止长时间饱和. */
#ifndef LQR_TRIM_KI
#define LQR_TRIM_KI 0.07f
#endif

/* MATURE/LQR 滚转环 (论文 13.14): 独立 PID 作用于 tan(γ), 输出左右腿长差
 * ∆hroll = clamp(PID(0 - tanγ), ±0.12m)。kp=0.5, ki=2e-4, kd=2.0(论文,
 * 未乘周期); 本工程 PID 乘 dt, kd 按周期重取 0.03(与起身一致)。积分项
 * 去掉稳态 roll 偏置, 但 ki 取小避免与 LQR/腿长环打架。 */
#ifndef MATURE_ROLL_KP
#define MATURE_ROLL_KP 0.30f
#endif
#ifndef MATURE_ROLL_KI
#define MATURE_ROLL_KI 0.05f
#endif
#ifndef MATURE_ROLL_KD
#define MATURE_ROLL_KD 0.04f
#endif
#ifndef MATURE_ROLL_MAX
#define MATURE_ROLL_MAX 0.030f  /* 单腿横滚差动上限 m: 限幅过大会把左右腿长拉成劈叉 */
#endif
#ifndef MATURE_ROLL_I_MAX
#define MATURE_ROLL_I_MAX 0.015f /* 横滚积分上限 m, 防止稳态小滚转/传感器偏置长期风卷成腿长不对称 */
#endif

/* 转向载荷转移前馈 (论文 13.14 式161): 在左右虚拟腿推力上叠加反号项，
 * 抵消高速转向时离心力造成的左右轮载荷转移。 */
#ifndef MATURE_TURN_LOAD_TRANSFER_ENABLE
#define MATURE_TURN_LOAD_TRANSFER_ENABLE 1
#endif
#ifndef MATURE_TURN_LOAD_TRANSFER_GAIN
#define MATURE_TURN_LOAD_TRANSFER_GAIN 1.0f
#endif
#ifndef MATURE_TURN_LOAD_TRANSFER_MAX_N
#define MATURE_TURN_LOAD_TRANSFER_MAX_N 35.0f
#endif

/* 转向时暂挂 LESO：平面/局部辨识模型对偏航旋转的失配会被观测器误当
 * 轮/腿矩扰动，导致原地转向偏心漂移和腿摆不对称。 */
#ifndef MATURE_LESO_TURN_GATE_RAD_S
#define MATURE_LESO_TURN_GATE_RAD_S 0.02f
#endif

/* 起身伸腿开关: 1=走仿真验证过的起身流程 (能量整形摆正 -> 稳定保持 -> 以
 *   LEG_RAISE_RATE 伸到 LEG_NOMINAL 并交给 LQR);
 * 0=台架调试模式, 跳过摆正/伸腿, 直接在当前腿长上跑 LQR(腿长环只保持)。
 * 注意: 0 模式在短腿区(<=151mm)是已知退化区, 实测会激励腿摆振荡, 只用于
 * 静态调试, 不要在车体被架子托住时用 0 模式做平衡测试。 */
#ifndef CHASSIS_STANDUP_EXTEND
#define CHASSIS_STANDUP_EXTEND 1
#endif

/* 起身路由 (2026-12-10): 起身 = 倒地恢复, 两种调度方式共用同一套
 * fsm_recovery.c 控制代码, 只用宏切换顶层怎么接:
 * 1 = 走 FSM: 进入 CHASSIS_MODE_RECOVERY 由 FsmCore 调度, 恢复期间
 *     FaultDetect 关闭 (PDF 11.2), 安全判据由 fsm_recovery 内部接管;
 * 0 = 旧布局: 保持 CHASSIS_MODE_MATURE, chassis.c 直接调用 FsmRecovery_Step,
 *     故障检测/接触检测行为与改版前完全一致, 用于台架 A/B 对比。
 * 改这个宏不需要改控制代码, 交接仍走 StandupHandover -> MATURE LQR。 */
/* 未 arm 时的台架驻车保持 (ChassisDebugParkHold)。默认关闭: 上电只保持
 * DM 使能零力矩, 不主动输出腿长/摆角闭环, 等 B,1 后再进 Recovery。 */
#ifndef CHASSIS_PARK_HOLD_ENABLE
#define CHASSIS_PARK_HOLD_ENABLE 0
#endif

#ifndef CHASSIS_STANDUP_IN_RECOVERY
#define CHASSIS_STANDUP_IN_RECOVERY 1
#endif

/* 实车底盘是否要求云台板链路保活: 1 = 云台板 0x313 失联/未接入即失能底盘,
 * 直到云台板再发消息 (使能源也改为云台板链路, 不再依赖底盘板自身 USB B,1)。
 * 台架单底盘 USB 调试时置 0 恢复旧行为 (USB B,1 使能)。 */
#ifndef CHASSIS_REQUIRE_GIMBAL_LINK
#define CHASSIS_REQUIRE_GIMBAL_LINK 1
#endif

/* Mature 纵向新层总开关 (2026-12-10):
 * 0 = 台架老测法: 速度指令直通、无摆腿前馈/防翻/大摆角降权/防劈叉,
 *     只验证 LQR 表本身的输出方向与效果;
 * 1 = 打开 13.12 指令整形、15.2 摆腿前馈、13.13 防翻、15.4 大摆角降权、
 *     13.14 防劈叉。 */
#ifndef CHASSIS_MATURE_ADVANCED_ENABLE
#define CHASSIS_MATURE_ADVANCED_ENABLE 0
#endif

/* FSM 特种动作总开关 (2026-12-10):
 * 0 = 台架老测法: MATURE 里不再生成 Jump/Flight/Step/Fallen 事件, 状态机
 *     只做电源/急停/异常, 起身仍由 chassis.c 直接调用 fsm_recovery (旧布局),
 *     等价于改版前的台架行为;
 * 1 = 允许 13.5 仲裁转入 JUMP / FLIGHT / STEP / 倒地 Recovery。
 * 台架折叠姿态下轮子不承重, 接触检测会误判腾空; 未使能时进 FLIGHT 会让
 * 之后的 arm 被原子态忽略, 而 FLIGHT 的腿矩会把腿向后甩 (2026-12-10 实测)。*/
#ifndef CHASSIS_FSM_SPECIAL_ACTIONS
#define CHASSIS_FSM_SPECIAL_ACTIONS 1
#endif

/* Mature 防劈叉环 (左右摆角差 -> 差动摆矩, 文档 13.14) */
#ifndef MATURE_SPLIT_ENABLE
#define MATURE_SPLIT_ENABLE 1 /* LQR 负责常态 yaw/差模; 仅在摆角差大越限时由保护环兜底 */
#endif
#ifndef MATURE_SPLIT_KP
#define MATURE_SPLIT_KP 200.0f /* N·m/rad: 强同步, yaw只允许小差角辅助转向 */
#endif
#ifndef MATURE_SPLIT_KD
#define MATURE_SPLIT_KD 10.0f  /* N·m/(rad/s), 强阻尼 */
#endif
#ifndef MATURE_SPLIT_MAX
#define MATURE_SPLIT_MAX 15.0f /* N·m */
#ifndef MATURE_SPLIT_START
#define MATURE_SPLIT_START 0.020f /* rad (~1.15°): 只允许很小差角辅助转向 */
#endif
/* 小陀螺离心补偿: 旋转使腿摆差模(剪刀)受到离心负刚度, 随 ω² 增加
 * 防劈叉环的刚度/阻尼, 并随转速收紧死区, 避免高速自转腿摆差变大. */
#ifndef MATURE_SPIN_SPLIT_KP
#define MATURE_SPIN_SPLIT_KP 2.0f /* N·m/rad per (rad/s)^2 */
#endif
#ifndef MATURE_SPIN_SPLIT_KD
#define MATURE_SPIN_SPLIT_KD 0.6f /* N·m/(rad/s) per (rad/s)^2 */
#endif
#ifndef MATURE_SPIN_SPLIT_OMEGA2_MAX
#define MATURE_SPIN_SPLIT_OMEGA2_MAX 16.0f /* (rad/s)^2, 对应 4 rad/s */
#endif
/* yaw 误差门控防劈叉: 有 yaw 误差(转向/纠偏)时允许左右腿差模参与控制,
 * yaw 误差接近 0 才要求腿摆同步; 中间平滑过渡. */
#ifndef MATURE_SPLIT_YAW_SYNC_RAD
#define MATURE_SPLIT_YAW_SYNC_RAD 0.03f /* ~1.7°: 死区内同步保护满权重 */
#endif
#ifndef MATURE_SPLIT_YAW_FREE_RAD
#define MATURE_SPLIT_YAW_FREE_RAD 0.10f /* ~5.7°: 超过则完全交给 LQR+yaw */
#endif
#endif

/* 0: 台架起身; 1: 六自由度仿真中的倒地恢复候选。
 * 候选尚未通过侧倒/翻覆验证，不作为固件默认动作。 */
#ifndef CHASSIS_RECOVERY_FALL_SEQ
#define CHASSIS_RECOVERY_FALL_SEQ 1
#endif

/* 重心前偏补偿量 (m): 按 MJCF 实际质心 (相对轮轴 +1.6mm, 基本居中)。
 * 摆角参考 θ_ref = -Δx/l, 与腿长反比, 在平衡阶段实时计算。 */
#ifndef CHASSIS_COM_FWD_BIAS
#define CHASSIS_COM_FWD_BIAS 0.0016f
#endif
#define DBG_LOG_CH 34
#define DBG_LOG_N  1400  /* 34ch x 1400 x 4B = 190400B, 约 1.40s */
#ifndef STANDUP_USE_VELOCITY_LOOP
#define STANDUP_USE_VELOCITY_LOOP 0
#endif

#endif /* CHASSIS_DEF_H */
