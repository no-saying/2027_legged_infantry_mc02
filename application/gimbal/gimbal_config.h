/**
 * @file gimbal_config.h
 * @brief 云台整车参数: 控制周期、电机、惯量/阻尼/摩擦、限幅
 *
 * 注意:
 *   1. 单位 m / rad / kg / kg·m^2 / N·m / A;
 *   2. 标 TODO 的数值必须按 datasheet / 系统辨识 / CAD 填写, 填好前禁止上电;
 *   3. yaw/pitch 电机均为 DM4310 (达妙 MIT 模式力矩控制, 复用底盘 DM 力矩通路).
 */
#ifndef GIMBAL_CONFIG_H
#define GIMBAL_CONFIG_H

/* ======================== 控制周期 ======================== */
#define CFG_GIMBAL_CTRL_PERIOD_S  0.002f   /* 500 Hz */

/* ======================== 电机 (DM4310, 24V) ======================== */
/* DM 电机两个 ID: 命令 CAN ID (=tx_id) 与 反馈 CAN ID (=rx_id, 即用户在
 * DM 软件里配好的 "master id"). 代码侧只需按这两个 ID 收发, 无需改 dmmotor.c. */
#define CFG_GIMBAL_YAW_MOTOR_ID     0x001   /* yaw 命令 CAN ID (tx_id) */
#define CFG_GIMBAL_YAW_FB_ID        0x011   /* yaw 反馈 CAN ID (rx_id / master id) */
#define CFG_GIMBAL_PITCH_MOTOR_ID   0x004   /* pitch 命令 CAN ID (tx_id) */
#define CFG_GIMBAL_PITCH_FB_ID      0x008   /* pitch 反馈 CAN ID (rx_id / master id) */
/* USB GR 读回实测: yaw DM4310 PMAX=3.142 rad (非默认 12.5), VMAX=30, TMAX=10;
 * pitch 为默认 12.5/30/10. PMAX 不匹配会让位置反馈按 12.5/3.142 放大. */
#define CFG_GIMBAL_YAW_PMAX_RAD     3.142f
/* 同一 DM 总线上的拨盘电机 (shoot 子系统, 非云台): DM2325, 命令 0x003 / 反馈 0x002. */
/* 云台板 CAN 总线:
 *   CAN1: 上下板通信 0x312/0x313/0x314 + yaw DM4310 + 拨盘 DM2325
 *   CAN2: pitch DM4310
 *   CAN3: 左摩擦轮 C620 ID2 + 右摩擦轮 C620 ID4
 */

/* ======================== 惯量/阻尼/摩擦 (2026-12-22 复测 USB 辨识) ======================== */
#define CFG_GIMBAL_J_YAW          0.0302f /* yaw 轴惯量 kg·m^2 (2026-12-22 复测) */
#define CFG_GIMBAL_B_YAW          0.109f  /* yaw 粘滞 N·m·s/rad (2026-12-22 复测) */
#define CFG_GIMBAL_FC_YAW         0.860f  /* yaw 对称库伦 N·m (复测均值 0.818 + 少量余量) */
/* yaw 正/负方向前馈取复测动能摩擦 (拟合 0.862/0.774) */
#define CFG_GIMBAL_FC_YAW_POS     0.700f
#define CFG_GIMBAL_FC_YAW_NEG     0.600f
#define CFG_GIMBAL_J_PITCH        0.0347f /* pitch 轴惯量 kg·m^2 (2026-12-22 复测) */
#define CFG_GIMBAL_B_PITCH        0.038f  /* pitch 粘滞 N·m·s/rad (多速度综合回归) */
#define CFG_GIMBAL_FC_PITCH       0.083f  /* pitch 对称库伦 N·m (拟合均值 0.083) */
#define CFG_GIMBAL_FC_PITCH_POS   0.150f
#define CFG_GIMBAL_FC_PITCH_NEG   0.080f
/* pitch 低速静摩擦 (Stribeck) 补偿 */
#define CFG_GIMBAL_FS_PITCH_POS   0.200f
#define CFG_GIMBAL_FS_PITCH_NEG   0.115f
#define CFG_GIMBAL_VS_PITCH       0.025f
/* LQR 积分项: 消除静摩擦造成的稳态误差 */
#define CFG_GIMBAL_KI_YAW         80.0f   /* N·m/(rad·s) */
#define CFG_GIMBAL_KI_PITCH       80.0f   /* N·m/(rad·s) */
#define CFG_GIMBAL_I_LIMIT_YAW_NM 0.60f   /* 克服 yaw 静摩擦上限 */
#define CFG_GIMBAL_I_LIMIT_PITCH_NM 0.30f

/* ======================== 重力 (2026-12-19 斜坡准静态实测) ======================== */
#define CFG_GIMBAL_MASS_PITCH     0.20f   /* pitch 端质量 kg */
#define CFG_GIMBAL_COM_ARM_PITCH  0.0060f /* 重装后实测重力矩约 0.012 N·m (m*l≈0.0012 kg·m) */

/* ======================== 限幅/限位 ======================== */
#define CFG_GIMBAL_RECOVERY_KP       400.0f   /* Recovery 电机编码器保持刚度 (1/s^2) */
#define CFG_GIMBAL_RECOVERY_KD       36.0f    /* Recovery 电机编码器保持阻尼 (1/s) */
#define CFG_GIMBAL_RECOVERY_TORQUE_LIMIT_NM 5.0f /* Recovery 保持力矩限幅 (保守) */

#define CFG_GIMBAL_PITCH_LIMIT_RAD   0.44f    /* pitch 机械限位 ±25° */
#define CFG_GIMBAL_TORQUE_LIMIT_NM   10.0f    /* DM4310 TMAX 实测 10 N·m (GR 寄存器读回) */

/* 参考速度相位超前前馈 (仅前馈, 不改变闭环极点):
 * 低通后的参考角速度再乘该系数叠加到力矩输出, 抵消摩擦/滤波引起的
 * 稳态相位迟滞; 输出限幅避免高速自瞄轨迹过补偿. */
#define CFG_GIMBAL_LEAD_YAW_NM_PER_RADPS    2.50f
#define CFG_GIMBAL_LEAD_PITCH_NM_PER_RADPS  3.50f
#define CFG_GIMBAL_LEAD_LIMIT_NM            0.60f

#endif /* GIMBAL_CONFIG_H */
