# LQR 修改日志

本文件按时间记录 LQR 固件及仿真变更。后续变更追加在最新记录前，历史数据保留原条件，不能当作当前参数或当前验证结果。

## 2026-12-10：调整轮腿反馈与腿长调度（当前固件源码）

针对刹车时轮矩饱和和腿部参与不足，基于完整 A/B 在各腿长节点重新求解 DARE，没有单独缩放 K 的某一行或某一列。0.15～0.25 m 使用速度权重 Qv=6000、轮矩代价 R=16、腿矩代价 R=0.1；保留摆角差权重 3000，短腿仍按既有方案调度。0.25～0.28 m 渐变，0.28 m 及以上回到原 Qv=4000、轮 R=4、腿 R=0.3。表覆盖 100～330 mm 的 13 节点，虚拟轮矩限幅仍为每轮 ±3 N·m、腿摆力矩每腿 ±12 N·m，关节电机软件限幅每个 ±40 N·m。

0.19 m 时，轮矩行速度系数由约 21.3/20.5 降至 13.1/13.1，俯仰系数由约 32.2/32.8 降至 20.5/21.3；腿矩行速度系数由约 −3.3/−4.2 变为 −12.7/−12.8。实际输出由完整状态误差、配平和限幅共同决定，不能只看某一列。新表已写入 `application/chassis/model/lqr_ident_table.c/.h` 并使用 ARM 工具链编译；**未烧录，实车输出方向和效果未验证**。

正常 LQR 验证为 151/151：包含双向初速停车、速度指令、扰动、13 节点、中点和升降腿；另有 30 项相关单测通过。±1 m/s 初速仿真首次进入 |v|<0.05 m/s 约 0.81～0.82 s，之后有约 0.07 m/s 反向回位，15 s 末约 0.01 m/s。旧表对应首次进入约 0.82 s，新表刹车并未明显加快。前向 1 m/s 初速停车时左/右轮累计顶满约 45/12 ms，旧表约 15/13 ms；没有实现所有工况更少顶满。

逐毫秒统计的 151 场景内各电机指令绝对值峰值：DM ID1～ID4 分别为 30.15、38.21、30.01、31.79 N·m，左右轮各 3 N·m；各峰值不一定同时发生。四个 DM 在这些工况中没有达到 39.9 N·m 近限阈值。关节指令包含支撑与摆腿分量。统计使用仿真传感器及映射后的软件命令，不能等同电机实测力矩。

实验性倒地恢复三个无初始轮体重叠场景在 35 s 内满足稳定判据，但该恢复分支默认关闭、云台归向仍为仿真占位，三个场景不证明任意姿态可恢复。前序失败和仿真假设见 [倒地恢复开发记录](倒地恢复修改说明.md)。IMU 姿态计算及仿真碰撞仍需实机核验。

左右腿输出检查：静止仿真第一拍参考摆角速度分别约 −0.15/+0.15 rad/s，造成虚拟腿矩约 −5.83/−1.64 N·m；约 0.1 s 后为 −3.73/−3.62 N·m。该瞬态来自左右参考分别限速趋向配平点，长期左右偏差也受模型配平与差动反馈影响；尚未证明这套左右不对称适合实车。

完整设计、逐电机统计、验证报告与限制见 [本次验证说明](validation/lqr_leg_rebalance_20261210/scheduled/说明.md)。复现当前表：

```bash
python3 tools/chassis_model/write_firmware_lqr.py doc/validation/lqr_leg_rebalance_20261210/scheduled/lqr_scheduled.json
make -j8 GCC_PATH=/home/yeht/arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi/bin
```

待解决：降低大初速停车的轮矩饱和而不丢失刹车能力；核查左右腿配平及起始差动瞬态；核对实际电机和传感器符号；扩展接触、状态估计误差、延迟和任意倒姿验证。DM 电机离线按用户说明视为手动断电，不作为故障根因。

## 2026-12-10：全腿长调参（历史版本，已被上条覆盖）

更新于 2026-12-10。实际固件 C 的 K 调度已从六节点 176～289 mm 扩展至 **13 节点 100～330 mm**。当时默认与关闭录波版均已编译；本段的参数、报告和命令属于历史版本。

## 控制设计

节点为 `100 / 115 / 125 / 150 / 176 / 190 / 220 / 250 / 280 / 289 / 300 / 315 / 330 mm`。每个节点独立求承重机械配平，用真实 C 腿长环回放确认静态工作点，再在同一输出链和 1 ms 控制周期下辨识 A/B，变换完整基底后重新求离散 DARE。固件按左右腿长分别钳在表内、取平均插值整张 K；不会再把 100 mm 钳成 176 mm。

基底仍为 `[-s,-s_dot,-phi,+phi_dot,thetaL,thetaLdot,thetaR,thetaRdot,pitch,pitchdot]`，控制律仍为 `u_trim-K(x-x_ref)`。正速度是前进，正腿摆角是向后摆，世界摆角为 `theta_leg-pitch`。没有单列翻号、强制刹车前摆或拆掉俯仰反馈。

普通腿长的基础 `Q=[200,4000,2000,1000,300,60,300,60,2000,200]`，`R=[4,4,0.3,0.3]`。另加 `3000*(thetaL-thetaR)^2`，约束长腿下左右分叉；完整 Q 的摆角对角为 3300，交叉项为 -3000，因此基础对角数组不是完整 Q。

100～115 mm 使用摆角速度代价 `Q[5]=Q[7]=6`、轮矩代价 `R[0]=R[1]=40`；115～150 mm 按节点腿长线性回到 60 / 4，150 mm 以上使用普通代价。每个节点重新求整张 K，运行时插值 K；没有在运行时缩放某几列。这样短腿既保留摆腿响应，又避免轮腿在近折叠机构上激烈争抢。各节点的完整 `Q_by_node/R_by_node` 和局部闭环谱半径记录在设计 JSON。

原有速度/加速度高度调度、3 m/s³ 加加速度限制、位置轨迹积分、俯仰反馈和最终力矩/摆角保护继续生效。测试指令没有降低：全部节点与中点仍执行双向 ±0.6 m/s 阶跃。

## 实际 C 和仿真的配套修复

- `lqr_ident_table.c/.h`：导出 13 节点 K、配平姿态、轮腿配平力矩和每腿承重轴向力。`balance_control.c` 的调度上下限从真实表首末节点读取。
- `lqr_gain.c`、`leg_length_ctrl.c`、`fsm_mature.c`：Mature 腿长环使用同一承重配平的轴向前馈，再除以世界腿摆角余弦；配平快照也使用相同前馈，所需初始积分约为零。实车运行和全量仿真均冷启动积分。Recovery/Flight/Step 进入相关阶段清除该前馈，继续各自支撑策略。
- `fsm_mature.c`：100 mm 入口不再被严格 `>0.10` 判据误判并跳到 250 mm；短腿到达合法目标后不再持续叠加最多 90 N 的脱困力，脱困门限取 `min(148 mm, 两腿参考较小值-3 mm)`。
- `leg_length_ctrl.c`：原 320 mm 切力点位于 330 mm 工作区内，现改为工作区外 340 mm 越程硬切。工作参考仍钳在 100～330 mm，原速度、过冲与力矩保护保留。**340 mm 是软件越程阈值，不能当作已验证的实车机械限位。**
- `standup_handover.c/.h`：增加实例工作高度 setter，使真实 C 高度链能保持各个目标。默认交接后高度仍为 **190 mm**，起身 `LEG_NOMINAL=185 mm`、恢复收腿 115 mm 保持原值；没有把实车默认目标设为 100 或 330 mm。
- `chassis_config.h`：将未使用的旧下限声明 125 mm 同步为 100 mm；运动学下限 100 mm 和上限 330 mm 本轮没有继续扩大。
- MuJoCo 关节限位：原 rocker1 与被动关节下限挡住了已拟合的 100 mm CAD 闭环姿态。仿真 rocker_R1/L1 下限改为 1.05/1.00 rad，knee/rocker2 下限改为 -0.08 rad，仅代表 CAD 仿真包络，未修改实车关节保护或证明实体机械余量。

`output_map.c` 原有耦合补偿在 125 mm 以下保持端点值，本轮没有外推它；K 的全范围辨识与验证都包含该真实 C 行为。

## 验证

**151/151 实际 C + MuJoCo 场景通过，43/43 单测通过。** 全量验证直接编译固件默认表，没有 `--gain-table` 或误差包络覆盖；每项 15 s，C 周期 1 ms、物理步长 0.1 ms。覆盖：

- 13 节点各 7 项：静止、双向 ±0.3 m/s 斜坡、±0.6 m/s 阶跃和 ±0.5 m/s 初速刹车，共 91 项。
- 12 中点各 3 项：静止与双向 ±0.6 m/s 阶跃，共 36 项。
- 100→330、330→100 mm 全程升降，共 2 项。
- 旧版 22 项：名义高度的速度跟踪、长保持、换向、±1 m/s 初速、±20 N 短推、加载高度回到名义高度及日志交接入口。

每个稳态高度都单独设置并检查，不允许悄悄回到 190 mm 后算通过。行驶峰值门限仍为 `1.12*|指令|+0.005`，停车反向峰值门限仍为 `0.1*|指令|+0.01`，没有放宽速度验收。末 1 s 另检查速度 <0.03 m/s、位置误差 <0.1 m、角速度/摆角误差 <0.05、腿长跟踪误差 <10 mm、接触率 >99%；固定高度终点高度误差 <10 mm、参考高度误差 <2 mm。

为测试工作区边缘的瞬态，物理腿长验收界限由旧测试的 125～340 mm 改为 **90～340 mm**，并非要求动态时刻严格不越过 100/330 mm。参考始终限于 100～330 mm。330 mm 的五次运动学拟合导数在零摆角虚功检查中最大误差约 1.8%；测试在此端点明确采用 2% 界限，其余节点保留原绝对误差界限，并另检验 C 自身拟合坐标中的功率一致性。

双向 ±0.6 m/s 阶跃结果（前进 / 后退）：

| 目标高度 mm | 最大绝对速度 m/s | 松杆后反向峰值 m/s |
|---|---:|---:|
| 100 | 0.6696 / 0.6721 | 0.0621 / 0.0647 |
| 115 | 0.6583 / 0.6579 | 0.0590 / 0.0415 |
| 125 | 0.6574 / 0.6555 | 0.0472 / 0.0397 |
| 150 | 0.6497 / 0.6497 | 0.0347 / 0.0345 |
| 176 | 0.6467 / 0.6462 | 0.0316 / 0.0320 |
| 190 | 0.6459 / 0.6453 | 0.0311 / 0.0314 |
| 220 | 0.6447 / 0.6441 | 0.0305 / 0.0308 |
| 250 | 0.6443 / 0.6434 | 0.0300 / 0.0309 |
| 280 | 0.6457 / 0.6450 | 0.0350 / 0.0346 |
| 289 | 0.6460 / 0.6453 | 0.0364 / 0.0352 |
| 300 | 0.6462 / 0.6456 | 0.0395 / 0.0361 |
| 315 | 0.6461 / 0.6458 | 0.0475 / 0.0395 |
| 330 | 0.6440 / 0.6442 | 0.0364 / 0.0415 |

![全腿长速度与高度验收](validation/full_length_20261210.png)

默认 ARM 构建 FLASH **195008 B**，关闭录波构建 **179612 B**；产物 `build/Basic_Framework_MC02.elf/.hex/.bin`。仍有已有未使用参数/函数和 RWX 段等构建告警。

## 复现与文件

设计源：`tools/chassis_model/k_tuning_20261210/full_length/scheduled_full_range.json`，同目录保存 13 个 `firmware_trim_*.npz/.json`。配平可逐个使用 `solve_firmware_lqr_trim.py --length ... --output ...` 重建；它保存真实 C 腿环状态，C 结构布局变更后必须重建快照。

```bash
python3 tools/chassis_model/identify_lqr_table.py --position-weight 200 --speed-weight 4000 --yaw-weight 2000 --yaw-rate-weight 1000 --swing-weight 300 --hip-r-weight .3 --wheel-r-weight 4 --design-without-stiction --loaded-trims tools/chassis_model/k_tuning_20261210/full_length/firmware_trim_*.npz --output-json tools/chassis_model/k_tuning_20261210/full_length/design_qv4000.json --output-npz /tmp/full_length_design.npz
python3 tools/chassis_model/retune_lqr_weights.py tools/chassis_model/k_tuning_20261210/full_length/design_qv4000.json --speed-weight 4000 --swing-difference-weight 3000 --short-leg-hold .115 --short-leg-end .150 --short-wheel-r-weight 40 --short-swing-rate-weight 6 --output tools/chassis_model/k_tuning_20261210/full_length/scheduled_full_range.json
python3 tools/chassis_model/write_firmware_lqr.py tools/chassis_model/k_tuning_20261210/full_length/scheduled_full_range.json
python3 -m unittest discover -s tools/chassis_model -p 'test_*.py'
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 tools/chassis_model/validate_fsm_control.py --jobs 16 --length-design tools/chassis_model/k_tuning_20261210/full_length/scheduled_full_range.json --output /tmp/full_length_validation
make -j4 GCC_PATH=/home/yeht/arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi/bin
```

[最终报告](validation/full_length_20261210.json)、[抽样 CSV](validation/full_length_20261210.csv.gz)、[构建与指纹](validation/full_length_20261210_build.json)、[单测日志](validation/full_length_20261210_tests.log)。源码、模型、配平文件和设计源哈希记录在报告中。

本结果覆盖仿真中的平衡阶段与若干交接入口，使用理想状态/接触/执行器；不含真实 CAN 延时、完整估计器和故障检测、侧向/滚转自由度及台架摆正到起身全过程。K 仍是一维平均腿长调度，不是任意左右高度差的二维控制器。不能据此宣布实车全范围已解决。本轮未烧录，DM 掉线继续按手动断电处理。
