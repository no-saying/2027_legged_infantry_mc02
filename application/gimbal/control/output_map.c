/**
 * @file output_map.c
 * @brief 云台力矩 → DM4310 MIT 力矩指令 (同底盘 output_map)
 *
 * DM4310 MIT 模式力矩直通: OPEN_LOOP + DMMotorSetRef(torque) + Enable,
 * 与底盘腿同一套 DM 力矩通路. 电机方向由 dmmotor 的 motor_reverse_flag 处理.
 */
#include "output_map.h"
#include "motor_def.h"
#include "bsp_can.h"
#include <math.h>

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* DM4310 yaw/pitch 电机初始化 (MIT 模式力矩直通), 挂 CAN1.
 * TODO: 确认 CAN 总线 (hcan1/hcan2) 与 p/v/t 限幅 (按 datasheet/实测标定). */
void GimbalOutputMap_Init(GimbalContext *ctx)
{
    const DM_Motor_Limit_s limits = {
        .p_max = 12.5f,                          /* TODO 标定 */
        .v_max = 30.0f,                          /* TODO 标定 */
        .t_max = CFG_GIMBAL_TORQUE_LIMIT_NM,
    };
    const DMMotor_Torque_Config_s torque_cfg = {
        .torque_limit = CFG_GIMBAL_TORQUE_LIMIT_NM,
        .stopped_speed = 0.05f,
    };
    Motor_Init_Config_s cfg = {
        .can_init_config = { .can_handle = &hcan1 },
        .controller_setting_init_config = {
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
    };

    if (ctx == NULL)
        return;

    /* yaw DM4310 */
    cfg.can_init_config.tx_id = CFG_GIMBAL_YAW_MOTOR_ID;
    cfg.can_init_config.rx_id = CFG_GIMBAL_YAW_FB_ID;
    ctx->yaw_motor = DMMotorInit(&cfg);
    if (ctx->yaw_motor != NULL)
    {
        DMMotorSetDMType(ctx->yaw_motor, DM4310);
        DM_Motor_Limit_s yaw_limits = limits;
        yaw_limits.p_max = CFG_GIMBAL_YAW_PMAX_RAD;
        DMMotorSetLimits(ctx->yaw_motor, &yaw_limits);
        DMMotorSetTorqueConfig(ctx->yaw_motor, &torque_cfg);
        DMMotorSetControlMode(ctx->yaw_motor, DM_CTRL_MIT);
        DMMotorSetRef(ctx->yaw_motor, 0.0f);
        DMMotorEnable(ctx->yaw_motor);
    }

    /* pitch DM4310 */
    cfg.can_init_config.tx_id = CFG_GIMBAL_PITCH_MOTOR_ID;
    cfg.can_init_config.rx_id = CFG_GIMBAL_PITCH_FB_ID;
    ctx->pitch_motor = DMMotorInit(&cfg);
    if (ctx->pitch_motor != NULL)
    {
        DMMotorSetDMType(ctx->pitch_motor, DM4310);
        DMMotorSetLimits(ctx->pitch_motor, &limits);
        DMMotorSetTorqueConfig(ctx->pitch_motor, &torque_cfg);
        DMMotorSetControlMode(ctx->pitch_motor, DM_CTRL_MIT);
        DMMotorSetRef(ctx->pitch_motor, 0.0f);
        DMMotorEnable(ctx->pitch_motor);
    }
}

void GimbalOutputMap_Apply(const GimbalTorqueCmd_t *tau, GimbalContext *ctx)
{
    float tau_yaw, tau_pitch;

    if (tau == NULL || ctx == NULL)
        return;

    tau_yaw = clampf(tau->yaw, -CFG_GIMBAL_TORQUE_LIMIT_NM, CFG_GIMBAL_TORQUE_LIMIT_NM);
    tau_pitch = clampf(tau->pitch, -CFG_GIMBAL_TORQUE_LIMIT_NM, CFG_GIMBAL_TORQUE_LIMIT_NM);

    /* 急停/非有限值 → 零力矩 */
    if (ctx->guard_estop || !isfinite(tau_yaw) || !isfinite(tau_pitch))
    {
        tau_yaw = 0.0f;
        tau_pitch = 0.0f;
    }

    if (ctx->yaw_motor != NULL)
    {
        ctx->yaw_motor->motor_settings.outer_loop_type = OPEN_LOOP;
        ctx->yaw_motor->motor_settings.close_loop_type = OPEN_LOOP;
        DMMotorSetRef(ctx->yaw_motor, tau_yaw);
        DMMotorEnable(ctx->yaw_motor);
    }
    if (ctx->pitch_motor != NULL)
    {
        ctx->pitch_motor->motor_settings.outer_loop_type = OPEN_LOOP;
        ctx->pitch_motor->motor_settings.close_loop_type = OPEN_LOOP;
        DMMotorSetRef(ctx->pitch_motor, tau_pitch);
        DMMotorEnable(ctx->pitch_motor);
    }

    ctx->torque_out.yaw = tau_yaw;
    ctx->torque_out.pitch = tau_pitch;
}
