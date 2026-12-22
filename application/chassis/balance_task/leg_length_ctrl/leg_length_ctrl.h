/**
 * @file leg_length_ctrl.h
 * @brief 腿长 PID + 重力前馈, 输出虚拟腿力 F_l (N)
 */
#ifndef CHASSIS_LEG_LENGTH_CTRL_H
#define CHASSIS_LEG_LENGTH_CTRL_H

#include "chassis_def.h"
#include "joint_state.h"
#include "controller.h"

typedef struct
{
    PIDInstance pid[CHASSIS_LEG_NUM];
    float force[CHASSIS_LEG_NUM];
    uint8_t swing_only[CHASSIS_LEG_NUM]; /* 1=Recovery 摆角优先段: 关闭腿长力/解耦/气弹簧, 关节力矩全给摆角 */
    float output_scale; /* 输出力平滑缩放 (DrawBack 起始软启动), 默认 1 */
    float gravity_scale;      /* 重力前馈开关 + PID 负载刚度缩放 */
    float gravity_ff_scale;   /* 单独缩放重力前馈 (不改变 PID 负载刚度) */ /* 1=正常落地支撑; 0=架空测试(无体重压在腿上) */
    float mass_scale;         /* 在线质量辨识: 缩放重力前馈质量 (默认 1) */
    float support_trim[CHASSIS_LEG_NUM]; /* >0: 加载配平轴向力；0: 质量模型前馈 */
    /* 车体俯仰角 (模型约定, 抬头为正, rad), 由调用方每拍更新。
     * 重力沿腿的分量取决于腿相对世界系的夹角 = 摆角 - 车体俯仰;
     * 只用机体系摆角会在车体俯仰时把补偿相位算错。 */
    float body_pitch;
    /* 突破推力 (N): 折叠段(130~148mm)需要远大于 90N 的力才能越过。
     * 由调用方平滑斜坡给出/撤掉, 叠加到腿长力的输出上。 */
    float breakaway;
    /* 腿长速率一阶低通状态 (用于阻尼项, 避免编码器噪声)。左右腿各一个,
     * 不能共用一个状态: 500Hz 循环里先算左腿再算右腿, 共用会互相污染滤波值,
     * 一条腿动会把阻尼扰动串到另一条腿。 */
    float len_rate_f[CHASSIS_LEG_NUM];
    /* 伸展速度环 (抬升阶段用, 比位置 PID+突破力优雅):
     * vel_ref>0 时直接控伸展速率, 积分项自动破静摩擦/楔死, 力按需增长;
     * vel_ref==0 时回退到位置 PID。 */
    float vel_ref;                          /* m/s, 0=位置模式 */
    float vel_integ[CHASSIS_LEG_NUM];       /* 速度环积分 (N) */
    /* 抬升伸展助力 (1=启用, 0=关闭): 车重全部压到腿上后, 几何减速 +
     * 关节摩擦让位置环在 5~10mm 误差处只能出几牛, 腿会停在目标下面几毫米
     * (实测 162.7/167.3 距目标 7.6mm 静止, 力 85N≈车重)。启用后在
     * 误差 >3mm 时平滑叠加最多 22N 助力, 误差收敛到 3mm 内自动消失,
     * 不会像常值推力那样顶过头。 */
    float extend_assist;
    /* 腿长速度阻尼 N·s/m. 承重平衡时需要 ~120 (车体质量大, ζ≈1);
     * 起身悬空时腿只有自身+轮子质量, 120 会在正常伸展速度 (0.3~1.3m/s)
     * 下产生 36~156N 的反向力, 把推进力抵消掉 → 33Hz 粘滑抖动。
     * 由调用方按阶段设置: 起身 40, 平衡 120。 */
    float damp;
    /* 重力前馈摆矩 M_theta (N·m), 由 LegGravityFeedforward 输出, 已乘
     * gravity_scale。调用方按需叠加到 leg_torque: 恢复/起身阶段没有 LQR
     * 配平前馈 u_d, 应叠加; MATURE 的 u_d 已含 theta=0 附近的自重摆矩,
     * 那里不要重复加。 */
    float moment[CHASSIS_LEG_NUM];
    /* 气弹簧补偿 (台架辨识前全 0):
     * gas_moment = -M_spring, 由 OutputMap 叠加到腿摆矩 (所有模式);
     * dbg_gas_force = 弹簧等效外撑力 (已从腿长力里减掉)。 */
    float gas_moment[CHASSIS_LEG_NUM];
    float gas_force[CHASSIS_LEG_NUM]; /* N, 气弹簧等效外撑力 F_spring (已从 force 扣掉) */
    float gas_front_torque[CHASSIS_LEG_NUM]; /* N·m, 电机空间, 直加在前关节 */
    float dbg_gas_force[CHASSIS_LEG_NUM];
    /* 调试: 上一次 Update 的力分解 (N), [0]=左 [1]=右 */
    float dbg_force[CHASSIS_LEG_NUM];
    float dbg_pid[CHASSIS_LEG_NUM];
    float dbg_ff[CHASSIS_LEG_NUM];
    float dbg_brk[CHASSIS_LEG_NUM];
    float dbg_assist[CHASSIS_LEG_NUM];
    float dbg_damp[CHASSIS_LEG_NUM];
    float dbg_moment[CHASSIS_LEG_NUM];
} LegLengthCtrl_t;

void LegLengthCtrl_Init(LegLengthCtrl_t *ll);
float LegLengthCtrl_Update(LegLengthCtrl_t *ll, int side,
                           const LegState_t *leg, float length_ref, float dt);
/* 只刷新气弹簧等效力/力矩和调试量, 不改 PID/总力; 供 Flight 悬空腿使用。 */
void LegLengthCtrl_UpdateGas(LegLengthCtrl_t *ll, int side,
                             const LegState_t *leg, float body_pitch);

#endif /* CHASSIS_LEG_LENGTH_CTRL_H */
