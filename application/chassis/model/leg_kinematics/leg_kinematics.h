/**
 * @file leg_kinematics.h
 * @brief 串联腿虚拟坐标运动学: 主动关节角 <-> (虚拟腿长 l, 摆角 theta)
 *
 * 方法来自 ZZU_LEG_CODE leg_kin_v3 的二维三次多项式形式, 但系数由
 * tools/chassis_model/generate_model.py 从当前 MJCF 按左右数据集分别重新拟合；
 * 拟合侧别继承生成器的 MJCF_SIDE 映射，尚未由独立实车验证。
 * 原因:
 *   - ZZU 原 cal_l/cal_sw 的零点/坐标基准与当前 MJCF 不一致;
 *   - CAD 两侧主动关节零点不对称, 不能用镜像近似。
 *
 * 拟合范围 = l ∈ [0.100, 0.330] m；运行时 2D 五次拟合误差
 *   l < 0.10 mm, theta < 0.0001 rad (当前 MJCF 采样点最大误差)。
 * 位置拟合误差不等于导数误差；330 mm 零摆角虚功检查的雅可比误差
 *   最大约 1.8%，其余已测节点小于 0.3%（见 test_physics_alignment）。
 * 2026-12-10: 下限从 0.125 扩到 0.100 (短腿/折叠位测试), 由 generate_model
 *   --lmin 0.10 重新采样拟合; 实车机械下限仍需台架验证。
 * 2026-12-14: 工作上限 LEG_KIN_LEN_MAX 提到 0.340 m (实车最大腿长约 340 mm)。
 *   系数仍用 0.100~0.330 的 CAD 拟合做外推, 在 0.34 m 处对 CAD 实测误差
 *   l ≤ 0.30 mm, theta ≤ 0.35 mrad (两侧一致)。不把全局拟合扩到 0.34:
 *   0.33~0.34 已接近机构奇异, 2D 五次多项式全局重拟合会把 0.10~0.33 的
 *   误差从 0.1 mm 拉到 ~0.4 mm、摆角 ~0.9 mrad; 外推反而更准。
 *   generate_model.py 已支持 --lmax 0.34 --kin-tol 1.6e-3 (含末端降权和
 *   poly3 装配分支剔除), 需要时再重新评估。
 * 注意 LQR 调度表 lqr_ident_table 仍到 0.330 m, 0.33~0.34 会按端点增益运行。
 *
 * 输入关节角约定: 实测标定后的 MJCF 主动关节角(见 joint_calibration)。
 * 摆角 theta 约定(PDF 8.1):
 *   theta = 0  虚拟腿竖直, 轮心在髋正下方
 *   theta > 0  腿向后摆(髋相对轮心前移)
 *   theta < 0  腿向前摆(髋相对轮心后移)
 *
 * 当前代码/仿真采用的侧别映射假设 (未独立验证物理侧):
 *   右侧组: MJCF *_R (+X), RF(ID2) + RR(ID4), q_active[0..1]
 *   左侧组: MJCF *_L (-X), LF(ID1) + LR(ID3), q_active[2..3]
 * STL 文件后缀及旧 ZZU 主动坐标名称与当前 body、joint 后缀相反；
 * 仅凭模型命名、拟合误差或 actuator/joint 断言不能确认实体侧别。
 * front/rear 是主动坐标, 与电机编码器通过标定矩阵 A 耦合, 不是逐项直连。
 */
#ifndef CHASSIS_LEG_KINEMATICS_H
#define CHASSIS_LEG_KINEMATICS_H

#include "chassis_def.h"

typedef enum
{
    LEG_SIDE_LEFT = 0,   /* 左侧组: 当前映射假设为 MJCF *_L, 电机 LF(ID1)/LR(ID3) */
    LEG_SIDE_RIGHT = 1,  /* 右侧组: 当前映射假设为 MJCF *_R, 电机 RF(ID2)/RR(ID4) */
} LegSide_e;

#define LEG_KIN_LEN_MIN 0.100f
#define LEG_KIN_LEN_MAX 0.340f

typedef struct
{
    float length;          /* l, m */
    float swing;           /* theta, rad */
    float jacobian[2][2];  /* d(l,theta)/d(front,rear) */
} LegVirtual_t;

void LegKinematics_Init(void);

/** @brief 正解: 该侧主动关节角 -> (l, theta) + 雅可比 */
void LegKinematics_Forward(LegSide_e side, float front, float rear,
                           LegVirtual_t *out);

/** Experimental full-rotation forward map. The front angle must be continuous;
 * rear remains in the calibrated length branch. Swing is unwrapped. This is
 * not yet wired into hardware recovery or the normal balance path. */
void LegKinematics_ForwardRotary(LegSide_e side, float front, float rear,
                                 LegVirtual_t *out);

/** @brief 逆解: (l, theta) -> 该侧主动关节角 (名义点线性初值 + 牛顿迭代) */
void LegKinematics_Inverse(LegSide_e side, float length, float swing,
                           float *front, float *rear);

/** @brief 关节速度 -> l_dot, theta_dot */
void LegKinematics_Velocity(LegSide_e side, float front, float rear,
                            float front_vel, float rear_vel,
                            float *length_dot, float *swing_dot);

/** @brief 关节力矩 -> 虚拟广义力 (F_l, M_theta) */
void LegKinematics_JointToVirtual(LegSide_e side, float front, float rear,
                                  float tau_front, float tau_rear,
                                  float *force_l, float *moment_theta);

/** @brief 虚拟广义力 -> 关节力矩 (J^T) */
void LegKinematics_VirtualToJoint(LegSide_e side, float front, float rear,
                                  float force_l, float moment_theta,
                                  float *tau_front, float *tau_rear);

/** @brief 虚拟广义力 -> 关节力矩 (三角解耦)
 *
 * 机构雅可比是上三角: ∂l/∂q_front ≈ 0, 前关节是**纯摆角执行器**,
 * 后关节才改腿长 (∂l/∂q_rear) 但同时强耦合摆角 (∂θ/∂q_rear ≈ 0.84)。
 * 用 J^T 映射时, 摆矩 M 会以 0.84·M 打进后关节, 把腿长打飞、机构折叠。
 * 这里改成:
 *   τ_front = ∂θ/∂q_front · M     (摆角只走前关节, 不影响腿长)
 *   τ_rear  = ∂l/∂q_rear  · F_l   (腿长只走后关节)
 * 摆角控制由此与腿长彻底解耦, 折叠/左右分叉消失。 */
void LegKinematics_VirtualToJointDecoupled(LegSide_e side, float front, float rear,
                                           float force_l, float moment_theta,
                                           float *tau_front, float *tau_rear);

#endif /* CHASSIS_LEG_KINEMATICS_H */
