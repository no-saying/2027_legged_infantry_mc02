/**
 * @file lqr_ident_table.h
 * @brief 云台系统辨识参数表 J/B/Fc (同底盘 lqr_ident_table)
 *
 * 辨识方法见 gimbal.md 第 8 节: 恒力矩阶跃测 J, 多档匀速测 B/Fc.
 * 2026-12-19 已通过 USB 直接力矩辨识填入 lqr_ident_table.c.
 */
#ifndef GIMBAL_LQR_IDENT_TABLE_H
#define GIMBAL_LQR_IDENT_TABLE_H

typedef struct
{
    float J;    /* 惯量 kg·m^2, TODO */
    float B;    /* 粘滞 N·m·s/rad, TODO */
    float Fc;   /* 库伦摩擦 N·m, TODO */
} GimbalAxisIdent_t;

typedef struct
{
    GimbalAxisIdent_t yaw;
    GimbalAxisIdent_t pitch;
} GimbalIdentTable_t;

const GimbalIdentTable_t *GimbalIdent_Get(void);

#endif /* GIMBAL_LQR_IDENT_TABLE_H */
