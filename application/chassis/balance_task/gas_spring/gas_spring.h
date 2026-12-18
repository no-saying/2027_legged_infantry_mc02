/**
 * @file gas_spring.h
 * @brief 左前/右前气弹簧的等效重力补偿 (沿虚拟腿的力 + 摆矩)
 *
 * 气弹簧 (18 mm 缸径, 230 mm, 行程 75 mm, 氮气) 沿左前/右前关节的连杆
 * 安装, 两端随连杆一起转, 是沿连杆轴线的两力构件; 最大腿长时约预压 5 mm,
 * 腿越短压缩越大, 因此它总是**帮助外撑**:
 *   - 腿长环要伸腿时, 弹簧替你出力 (可少给 F_l);
 *   - 要收腿/压缩弹簧时, 执行器必须额外克服它。
 *
 * 由于锚点几何未进模型, 这里不单独拆"弹簧力 x 力臂", 直接存台架辨识出的
 * **等效广义力对** (F_l, M_theta):
 *   F_l      沿虚拟腿 l 方向的等效力, N, 正 = 帮助外撑;
 *   M_theta  虚拟摆角方向的等效力矩, N·m, 正 = 使腿向后摆 (theta 增大)。
 * 关节力矩仍由输出映射的 J^T 换算, 与其它虚拟力完全一致。
 *
 * 辨识: 机器人架在台子上(腿悬空), 用 H 指令扫腿长, 稳态电机力矩经
 * MotorToActive + J^-T 得到实际 (F_l,M_theta), 再减去已验证的腿自 gravity
 * 前馈 (LegGravityFeedforward, load=0); 上扫+下扫平均抵消关节摩擦。
 * 工具: tools/bench_gas_spring_ident.py。
 *
 * 表为空/未标定时 GAS_SPRING_ENABLE=0, 行为与没有弹簧完全一致。
 */
#ifndef CHASSIS_GAS_SPRING_H
#define CHASSIS_GAS_SPRING_H

#include "chassis_def.h"

typedef struct
{
    float force_l;      /* N,   等效虚拟腿力, 正=帮助外撑 (本车弹簧不用) */
    float moment_theta; /* N·m, 等效摆矩, 正=theta 增大 (本车弹簧不用) */
} GasSpring_t;

/* 本车弹簧沿前关节连杆, 实测只有前关节受力. 先按常值前关节力矩补偿:
 * 台架 ID2 正力矩把右腿往负方向推, 所以右前需负向补偿抵消; 左前镜像取正.
 * 验证方向后把 ENABLE 置 1; 之后可按角度细化成曲线. */
#ifndef GAS_SPRING_FRONT_TQ_ENABLE
#define GAS_SPRING_FRONT_TQ_ENABLE 0
#endif
/* 实测 (台架恒力矩破静摩擦): 右前 2.2 N·m、左前 0.9 N·m.
 * 弹簧把腿往负摆角推; 右前补偿取负, 左前取正 (电机空间). */
#ifndef GAS_SPRING_FRONT_TQ_R
#define GAS_SPRING_FRONT_TQ_R 2.0f
#endif
#ifndef GAS_SPRING_FRONT_TQ_L
#define GAS_SPRING_FRONT_TQ_L 1.5f
#endif

/**
 * @brief 按腿长/世界系摆角取气弹簧等效力
 * @param length      虚拟腿长 l, m (内部钳到辨识表范围)
 * @param swing_world 腿在世界系的摆角 theta = swing + imu.pitch, rad
 * @param out         输出
 */
void GasSpring_Eval(float length, float swing_world, GasSpring_t *out);

#endif /* CHASSIS_GAS_SPRING_H */
