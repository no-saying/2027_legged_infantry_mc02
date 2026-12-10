> 2026-12-10 更新：当前实际固件使用 `lqr_ident_table.c/.h` 的 13 节点承重配平 K，覆盖 **0.100～0.330 m**，由真实 C 腿长环工作点辨识 A/B 后求离散 DARE。轴向支撑前馈与该配平一致，默认交接高度仍为 0.190 m。具体权重、全范围测试与已知限制见 [全腿长修改说明](../../../doc/LQR全腿长调参修改说明.md)。下面涉及旧解析 K、初始占位权重和旧范围的段落属于早期模型记录，不能视作当前固件配置。

# chassis/model 说明

本目录实现《串联腿机器人建模与控制开源文档》第一部分(第 3~8 节)的模型，数据来源为
`ZZU_LEG_CODE/model/mjcf/urdf总装_mujoco.xml`，通过
`tools/chassis_model/generate_model.py` 离线生成。

## 1. 文件与数据流

```
MJCF (urdf总装_mujoco.xml)
        │  generate_model.py: 闭链求解 + 腿长扫描 + poly3/poly2d 拟合 + LQR
        ▼
model_generated.h / model_generated.c / model_generated.json
        │
        ├── leg_kinematics.c   关节角 <-> (l, theta)，速度与力映射
        ├── leg_geometry.c     l -> l_b, l_w, I_leg, phi_b, phi_w
        ├── chassis_model.c    A_orig/B_u/B_x/B_offset -> A_L/B_L/U_d
        └── lqr_gain.c         腿长调度的 K(4x10) 插值
```

## 2. 侧别约定(重要)

**MJCF 的 L/R 与实物相反**：

| 物理 | MJCF | 主动关节 | DM 电机 |
|---|---|---|---|
| 右 | `thigh_L`, `rocker_L1_joint` | 前/后 | RF ID2 / RR ID4 |
| 左 | `thigh_R`, `rocker_R1_joint` | 前/后 | LF ID1 / LR ID3 |

`leg_kinematics` 对外只暴露 `LEG_SIDE_LEFT / LEG_SIDE_RIGHT`(物理侧)。两侧使用
**各自独立拟合**的多项式，不做镜像；生成脚本也按物理侧分别统计。

## 3. 运动学

- `leg_kin_v3` 的原始 `cal_l/cal_sw` 常数**没有直接复用**：它的零点/坐标基准与当前 MJCF 不一致
  (驱动关节=0 时 L=0.0866，而当前 MJCF 髋-轮心距离为 0.105 m)。
- 用当前 MJCF 按**物理左右分别**拟合 `l(front,rear)`、`theta(front,rear)`，两侧主动关节零点
  不对称，不做镜像近似。为覆盖 `l=0.125 m`，运动学由二维三次升为二维五次完全多项式。
- 生成拟合范围 **l = 0.125~0.330 m**；当前采样点最大误差：右腿长度 0.13 mm、摆角
  0.00039 rad；左腿长度 0.047 mm、摆角 0.000051 rad。生成脚本会在误差超过 0.5 mm 或
  0.0005 rad 时中止。
- 标定姿态 `l=0.330 m, theta=-90°` 在拟合范围内，正解误差 < 0.2 mm / 0.02°。
- 输入关节角约定：**标定后的 MJCF 主动关节角**。实物 DM 电机角度先经
  `sense_algorithm/joint_calibration.c` 转换（标定点：l=0.330 m / theta=-90°）。
- 逆解：名义点线性初值 + 4 次牛顿迭代；目标腿长限制在 0.125~0.330 m。
- 力映射：`tau = J^T [F_l, M_theta]`，`J = d(l,theta)/d(q)`；关节力矩 -> 虚拟力用 `J^-T` 与
  `(L,sw) <-> (l,theta)` 的雅可比变换。

## 4. 模型参数(由 MJCF 提取)

MJCF 原始刚体总质量为 `16.42555 kg`；整车实测为 `16.1 kg`。生成器按比例 `0.9801804`
缩放所有刚体质量和惯量，保留几何与质心位置。可用 `--target-mass-kg` 覆盖目标总质量。

| 参数 | 值 | 来源 |
|---|---:|---|
| m_body | 13.2138 kg | base_link，缩放后 |
| I_body_pitch | 0.0394493 kg·m² | base_link 绕 CAD X，缩放后 |
| I_body_yaw | 0.0222717 kg·m² | base_link 绕 CAD Z，缩放后 |
| m_wheel | 0.733948 kg | wheel，缩放后 |
| I_wheel_axis | 0.00189844 kg·m² | wheel 绕轮轴，缩放后 |
| m_leg | 0.709146 kg | 单腿 6 个 body 之和，缩放后 |
| R_wheel | 0.0735 m | wheel STL |
| R_half_track | 0.2042 m | 两轮心横向距离一半 |
| l_c | 0.03412 m | base CoM 相对髋点 |
| phi_c | 2.75707 rad | base CoM 方向(在髋点下方) |
| total_mass | 16.1 kg | 实车称重；MJCF 质量/惯量统一缩放 |

腿长相关质心/惯量使用 poly3 拟合；主动关节到虚拟腿状态使用二维五次拟合，系数见
`model_generated.c`。

## 5. 生成与验证

```sh
python3 tools/chassis_model/generate_model.py
```

- 输出 `model_generated.h/.c/.json`；修改 MJCF 或 `chassis_config.h` 后必须重新生成。
- 生成脚本会检查 LQR 闭环谱半径 < 1；当前最大约 0.99893（腿长网格 0.125~0.330 m）。
- `A_orig` 使用拉格朗日对称质量矩阵，主机验证 `max|A-Aᵀ|=0`；当前开环不稳定实极点约
  `+16.71`、`+24.29` rad/s。
- 主机数值交叉验证：C 实现的 `A_L/B_L/U_d` 与 Python 模型一致(差异仅 float 舍入)；
  运动学正逆解往返误差 < 1e-5 rad；力映射往返一致。

## 6. 当前限制 / TODO

1. **LQR 增益调度是一维(左右平均腿长)**；文档建议二维网格，后续可改为
   `[N_l][N_r]` 双线性插值。
2. **Q/R 为初始占位值** (`[100,10,100,10,500,20,500,20,2000,100]` / `0.5I`)，
   需按实车手感/稳定性重调。
3. 腿长模型有效范围 **0.125~0.330 m**；超出后 `ChassisModel_Update` 会钳位。实车常用区间
   仍建议保持在 0.167~0.330 m。
4. DM 电机反馈角度到 CAD 主动关节角的零点/耦合标定见
   `sense_algorithm/joint_calibration.c`（标定点 2026-12-02）。
5. 弹簧补偿、摩擦等未进入模型(文档也建议单独补偿)。
6. 两组关节分别拟合：当前生成器把 `*_R` 组标作右侧、`*_L` 组标作左侧，STL 文件及旧 ZZU
   主动坐标名称的后缀相反；两组关节零点不同。此映射尚未由独立实车观测确认。此前记录的镜像近似已在
   正常范围内验证，但仍建议再用第二个实测姿态交叉验证。
7. 当前 MATURE 平衡环实际从 `model_generated.c` 读取解析模型生成的 K/u_d；`identify_lqr_table.py`
   逐格输出完整诊断矩阵到 `lqr_gain_diagnostic.json`，尚未接入固件。使用 SciPy DARE 后，九格
   K 的闭环谱半径约 0.999997~0.999999；但静态残差每格均超限，所以这些矩阵都只是诊断结果。
   权重为俯仰 Q=500、轮矩 R=2、腿矩 R=10。
   实车辨识表完成校验并接入前，解析 K/u_d 不得用于实车平衡。
8. 摆角速度列需沿五连杆闭链可行速度方向同时更新主动与被动关节；辨识器现由闭链位形有限差分
   得到该速度向量。侧别命名约定见 `leg_kinematics.h`；命名统一不代表物理映射及闭环验证已通过。
9. 当前完整辨识仍被 `l=0.176 m` 静态前进加速度残差 `-4.164 m/s²` 拒绝；临时三点 K/u_d
   非线性回放在 `0.33~0.35 s` 腿长越界。均不能作为可用 K 的验收结果。
10. 纯 MJCF 总质心在 `θ_l=0` 时约在轮轴前 2~3 mm；套用旧固件 `-0.02/l` 摆角参考后约落到轮轴后
    23~25 mm，说明 MJCF 未体现代码假定的前向质心偏置。将 base_link 惯性位置前移 24.4 mm 的临时
    对照只把静态前进残差从约 -4.0 改善到 -3.2 m/s²。显式补偿降至 0.01 m 后，残差仍约
    -4.086 m/s²，`l=0.228 m` 临时解触及 ±4 N·m 轮矩限制；最终补偿值待实车辨识。
