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
#define CFG_GIMBAL_CTRL_PERIOD_S  0.001f   /* 1 kHz */

/* ======================== 电机 (DM4310, 24V) ======================== */
/* DM 电机两个 ID: 命令 CAN ID (=tx_id) 与 反馈 CAN ID (=rx_id, 即用户在
 * DM 软件里配好的 "master id"). 代码侧只需按这两个 ID 收发, 无需改 dmmotor.c. */
#define CFG_GIMBAL_YAW_MOTOR_ID     0x001   /* yaw 命令 CAN ID (tx_id) */
#define CFG_GIMBAL_YAW_FB_ID        0x011   /* yaw 反馈 CAN ID (rx_id / master id) */
#define CFG_GIMBAL_PITCH_MOTOR_ID   0x004   /* pitch 命令 CAN ID (tx_id) */
#define CFG_GIMBAL_PITCH_FB_ID      0x008   /* pitch 反馈 CAN ID (rx_id / master id) */
/* 同一 DM 总线上的拨盘电机 (shoot 子系统, 非云台): DM2325, 命令 0x173 / 反馈 0x273. */

/* ======================== 惯量/阻尼/摩擦 (TODO: 系统辨识) ======================== */
#define CFG_GIMBAL_J_YAW          0.0f    /* yaw 轴惯量 kg·m^2 */
#define CFG_GIMBAL_B_YAW          0.0f    /* yaw 粘滞 N·m·s/rad */
#define CFG_GIMBAL_FC_YAW         0.0f    /* yaw 库伦 N·m */
#define CFG_GIMBAL_J_PITCH        0.0f    /* pitch 轴惯量 kg·m^2 */
#define CFG_GIMBAL_B_PITCH        0.0f    /* pitch 粘滞 N·m·s/rad */
#define CFG_GIMBAL_FC_PITCH       0.0f    /* pitch 库伦 N·m */

/* ======================== 重力 (TODO: CAD/实测) ======================== */
#define CFG_GIMBAL_MASS_PITCH     0.0f    /* pitch 端质量 kg */
#define CFG_GIMBAL_COM_ARM_PITCH  0.0f    /* pitch 质心到轴距离 m */

/* ======================== 限幅/限位 ======================== */
#define CFG_GIMBAL_PITCH_LIMIT_RAD   0.44f    /* pitch 机械限位 ±25° */
#define CFG_GIMBAL_TORQUE_LIMIT_NM   10.0f    /* TODO DM4310 输出力矩限幅 N·m */

#endif /* GIMBAL_CONFIG_H */
