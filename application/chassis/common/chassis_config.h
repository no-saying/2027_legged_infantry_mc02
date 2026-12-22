/**
 * @file chassis_config.h
 * @brief 底盘整车参数：连杆几何、质量惯量、控制周期、限幅与检测阈值
 *
 * 对应文档: 《串联腿机器人建模与控制开源文档》
 *   - 几何/机体/轮/腿参数见 3.2~3.6
 *   - 限幅与门控见 8.3、11、12、13
 *
 * 注意:
 *   1. 所有长度单位 m, 角度 rad, 质量 kg, 惯量 kg·m^2, 力矩 N·m;
 *   2. 标有 TODO 的数值必须按 CAD/实测填写, 填好前禁止上电运行;
 *   3. 本文件与 PC 端模型生成脚本(建议放 tools/chassis_model/)使用同一套参数,
 *      修改后需重新生成 model/model_generated.h。
 */
#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* ======================== 控制周期 ======================== */
#define CFG_CTRL_PERIOD_S        0.001f   /* 1 kHz 控制周期 */
#define CFG_IMU_PERIOD_S         0.001f

/* ======================== 连杆几何 (TODO: CAD) ======================== */
#define CFG_LEG_LINK_OH          0.0f     /* 髋关节到大腿端 O-H, m */
#define CFG_LEG_LINK_HI          0.0f     /* 小腿 H-I, m */
#define CFG_LEG_LINK_AC          0.0f     /* 五连杆辅助杆长, m */
#define CFG_WHEEL_RADIUS_RW      0.0f     /* 轮半径 R_w, m */
#define CFG_WHEEL_HALF_TRACK_RL  0.0f     /* 半轮距 R_l, m */
#define CFG_BODY_COM_OFFSET_LC   0.0f     /* 机体质心偏移距离 l_c, m */
#define CFG_BODY_COM_ANGLE_PHIC  0.0f     /* 机体质心偏移角度 φ_c, rad */

/* 虚拟腿长工作范围，与 LEG_KIN_LEN_MIN/MAX 和调度表端点一致。 */
#define CFG_LEG_LEN_MIN          0.100f
#define CFG_LEG_LEN_MAX          0.340f  /* 正常运动范围上限 */

/* ======================== 质量与惯量 (TODO) ======================== */
#define CFG_MASS_BODY_MB         0.0f     /* 机体质量 */
#define CFG_INERTIA_BODY_IB      0.0f     /* 机体绕 X 轴惯量 */
#define CFG_INERTIA_BODY_IZZ     0.0f     /* 机体绕 Z 轴惯量 */
#define CFG_MASS_WHEEL_MW        0.0f     /* 单轮质量 */
#define CFG_INERTIA_WHEEL_IW     0.0f     /* 单轮转动惯量 */
#define CFG_MASS_LEG_L           0.0f     /* 左腿质量 */
#define CFG_MASS_LEG_R           0.0f     /* 右腿质量 */
#define CFG_INERTIA_LEG_L        0.0f     /* 左腿转动惯量 */
#define CFG_INERTIA_LEG_R        0.0f     /* 右腿转动惯量 */
#define CFG_MASS_LEG_MOTOR       0.0f     /* 腿电机质量(若已计入腿质量则填 0) */

/* ======================== 执行器限幅 ======================== */
#define CFG_WHEEL_TORQUE_MAX     6.0f     /* 新减速箱 6 N·m (旧箱 5 N·m) */
#define CFG_LEG_JOINT_TORQUE_MAX 30.0f    /* 关节力矩硬限 ±30 N·m (OutputMap 限幅, 留腿长环余量) */
#define CFG_LEG_PUSH_MAX         0.0f     /* 腿推力限幅 TODO */

/* ======================== LQR / 腿长控制 ======================== */
#define CFG_LQR_STATE_DIM        10
#define CFG_LQR_INPUT_DIM        4
#define CFG_SWING_LIMIT_MAX      0.314f   /* 18° */
#define CFG_SWING_GEOM_K         0.55f    /* 几何余量系数 */
#define CFG_SWING_FILTER_TAU_MIN 0.058f
#define CFG_SWING_FILTER_TAU_MAX 0.200f
#define CFG_SWING_GATE_ON        0.20f    /* 需求门控开启 m/s */
#define CFG_SWING_GATE_OFF       0.15f    /* 需求门控关闭 m/s */
#define CFG_SPEED_BASE           2.8f     /* 最大行进速度 m/s */

/* 腿长 PID (文档 13.14, 伸腿/收腿/过坎三组) */
#define CFG_LEGLEN_KP_EXT        1300.0f
#define CFG_LEGLEN_KI_EXT        0.5f
#define CFG_LEGLEN_KD_EXT        150000.0f
#define CFG_LEGLEN_KP_RET        1200.0f
#define CFG_LEGLEN_KI_RET        0.5f
#define CFG_LEGLEN_KD_RET        120000.0f
#define CFG_LEGLEN_KP_BANK       3000.0f
#define CFG_LEGLEN_KI_BANK       0.0f
#define CFG_LEGLEN_KD_BANK       80000.0f
#define CFG_LEGLEN_OUT_MIN       -400.0f
#define CFG_LEGLEN_OUT_MAX       400.0f

/* ======================== 检测阈值 (文档 11/14) ======================== */
#define CFG_OFFLINE_KLOW_L       0.2f
#define CFG_OFFLINE_KLOW_R       0.2f
#define CFG_OFFLINE_TIME_MS      20U
#define CFG_OFFLINE_TIME_GYRO_MS 100U
#define CFG_CONTACT_TIME_MS      10U
#define CFG_FAULT_WARN_TIME_S    0.20f
#define CFG_FAULT_DANGER_TIME_S  0.30f
#define CFG_FAULT_DEAD_TIME_S    0.05f
#define CFG_STEP_DEBOUNCE_MS     20U
#define CFG_JUMP_DEBOUNCE_MS     25U
#define CFG_JUMP_SPEED_MIN       1.0f
#define CFG_CROSS_BANK_DEBOUNCE_MS 10U
#define CFG_CROSS_BANK_COOLDOWN_MS 800U

/* 超时保护 (文档 11.5) */
#define CFG_TIMEOUT_FLIGHT_MS    1300U
#define CFG_TIMEOUT_JUMP_MS      2000U
#define CFG_TIMEOUT_STEP_MS      7500U /* 20 cm 台阶多阶段动作 ~5.8 s; 新模型收腿稍慢 */
/* 0 = 不设 FSM 级超时: Recovery 与起身共用同一段流程, 上电后可能长时间
 * 等待 B,1。超时由 FsmRecovery 内部按 STANDUP_TIMEOUT_MS (arm 后才计时)
 * 管理, 超时置 chassis_hard_stop。 */
#define CFG_TIMEOUT_RECOVERY_MS  0U

/* ======================== 功率 (文档 12) ======================== */
#define CFG_POWER_MIN_RATIO      0.7f     /* P_min = 0.7 * 裁判上限 */
#define CFG_POWER_ECONV_PCT      50.0f    /* 稳态能量工作点 50% */
#define CFG_POWER_DANGER_J       5.0f     /* 低于 5 J 直接限零 */
#define CFG_POWER_REF_MAX_W      100.0f   /* 常规超功率上浮 +100 W */

#endif /* CHASSIS_CONFIG_H */
