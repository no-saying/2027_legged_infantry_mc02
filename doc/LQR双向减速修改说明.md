# LQR 双向减速修改说明（历史记录）

> 本文记录 2026-12-09 的六节点方案，文内“当前”均指当时状态；当前固件及最新验证请看 [LQR 修改日志](LQR修改日志.md)。

日期为 2026-12-09。

## 1. 修改目标和当前状态

解决交接后速度持续增大、腿摆与减速需求不协调的问题，使前进和后退时的加速、减速均由轮子与腿共同完成。腿摆允许随状态跨过中线，幅度和时序由完整十态反馈、配平姿态及输出约束共同决定。

当前选中 `scheduled_pos200_yaw2000_swing300`，已导出到固件活动源码。MuJoCo 的六个设计节点、两个插值点及升降腿共 90/90 场景通过，导出后的默认入口复测 7/7 通过，27 项回归及 ARM 固件构建通过。此次尚未烧录，板载镜像版本待核对。

## 2. 完整控制律与 K 的重新设计

### 2.1 状态和物理方向

MuJoCo 的 `base_y` 与固件里程计 `s` 均以前进为正。控制器使用以下内部状态基底，参考值作相同变换。

```text
x = [-s, -s_dot, -phi, +phi_dot,
     theta_l, theta_l_dot, theta_r, theta_r_dot,
     pitch, pitch_rate]

u = [wheel_left, wheel_right, hip_left, hip_right]
```

对辨识得到的整套离散 A/B 进行基底变换后求解 DARE。设 `S` 为上述状态符号组成的对角阵，变换关系如下。

```text
A_firmware = S @ A_physical @ inv(S)
B_firmware = S @ B_physical
u = u_trim - K @ (x - x_ref)
```

`balance_control.c` 与 `output_host.py` 使用同一约定。正轮矩的滚动方向、腿矩与几何摆角的虚功关系、编码器与主动关节的力矩变换均有回归检查。

### 2.2 权重和调度

```text
Q = diag([200, 40, 2000, 1000, 300, 60, 300, 60, 2000, 200])
R = diag([4, 4, 0.3, 0.3])
```

相对首张加载配平表，位置权重从 50 提高到 200，yaw 角权重从 100 提高到 2000，两腿摆角权重从 100 提高到 300。位置权重用于改善回位收敛，yaw 和摆角权重用于改善高位反向减速后的残余偏航与腿摆。

K 保留全部四行十列耦合反馈，生成元数据中的 `gain_postprocessing` 为 `none`，运行时轮、腿行缩放均为 1。六个设计节点的局部闭环谱半径为 0.99875～0.99888。

设计腿长为 0.176、0.190、0.220、0.250、0.280、0.289 m。运行时根据实测左右腿长平均值，对 K、配平输入与配平姿态作一维线性插值。调度范围外使用端点值，当前闭环验收范围为 0.176～0.289 m。

### 2.3 配平与摩擦处理

先求承重状态下的机械配平，再求真实 C 腿长环的稳态内部状态。每个设计节点均通过 50 ms 静态回放。左右腿分别保存配平摆角，另外保存配平 pitch 和四路虚拟输入 `u_trim`。

`u_trim` 来自模型静态配平求解，用于提供平衡点所需的常值输入。速度变化引起的轮腿协调由完整 K 反馈产生。该静态输入及姿态参考在实车上的适配仍需核实。

辨识时暂时去除库仑摩擦并保留粘性阻尼，退出时恢复模型参数。稳态积分预置用于建立辨识工作点。90 项闭环验收使用原始关节摩擦，腿长环从零积分冷启动。

## 3. 固件控制链改动

### 3.1 平衡控制与增益表

`balance_control.c` 同步转换状态及参考，执行完整反馈并叠加表内启用的 `u_trim`。当前表的主要配置如下。

| 配置宏 | 值 | 含义 |
|---|---|---|
| `LQR_IDENT_GRID_N` | 6 | 六腿长节点 |
| `LQR_IDENT_CONTROL_PERIOD_S` | 0.001 | 平衡控制周期为 1 ms |
| `LQR_IDENT_EQUILIBRIUM_VALID` | 1 | 通过模型静态配平检查 |
| `LQR_IDENT_SIMULATION_CANDIDATE` | 1 | 保留仿真候选标记 |
| `LQR_IDENT_USE_TRIM_FEEDFORWARD` | 1 | 叠加静态配平输入 |
| `LQR_IDENT_USE_LOADED_TRIM` | 1 | 使用加载配平参考及对应任务分支 |
| `LQR_IDENT_USE_AUX_INTEGRAL` | 0 | 关闭附加速度和俯仰积分 |
| `LQR_IDENT_HAS_LEG_TRIMS` | 1 | 使用左右独立配平摆角 |

状态误差经过钳位，位置上限为 0.10 m，速度上限为 1.0 m/s。轮矩限幅为 ±3 N·m，虚拟腿矩限幅为 ±12 N·m，最终电机命令执行 ±40 N·m 限幅与关节保护。局部谱半径与包含钳位、接触和输出限制的闭环场景分别提供局部及动态验证依据。

### 3.2 位置、速度与姿态参考

`chassis.c` 在交接过渡期间使位置参考跟随实测位置，缓交完成时锁存当前位置，之后执行

```text
position_ref += speed_ref * dt
```

零速指令保持轨迹终点，位置反馈继续控制回位。pitch 与左右摆角参考从入口实测值限速趋近各自配平值。

加载配平表关闭旧静态摆角偏置、额外 pitch 偏置、速度误差摆角参考及位置误差慢积分。附加速度/俯仰积分由表宏强制禁止，调用方请求开启时仍保持禁止状态。

保留缓交完成后 0.5 s 的速度误差门控，上限为 0.12 m/s，之后放宽到 1.0 m/s。对照试验中，立即放开完整速度反馈导致 0.19 m、正向 1 m/s 工况持续轮矩饱和并跑飞，该试验改动已撤回。

### 3.3 腿长环承重

通用 PID 在误差死区内返回零，同时内部保留 Iout。腿长环现在在该死区内继续输出已积累的 Iout，使承重补偿在进入死区后持续生效。腿长 PID 的积分继续参与支撑。

验收沿用当前腿长环的力衰减、阻尼、助力与保护设置。仿真调用真实 C 腿长环和输出映射，并将最终限幅后的电机命令映回 MuJoCo 主动关节输入。

## 4. 文件改动索引

| 文件 | 对应内容 |
|---|---|
| [`balance_control.c`](../application/chassis/balance_task/balance_control.c) | 状态及参考基底、静态配平输入、附加积分开关、当前限幅说明 |
| [`leg_length_ctrl.c`](../application/chassis/balance_task/leg_length_ctrl.c) | 误差死区内保留已学到的积分承重补偿 |
| [`chassis.c`](../application/chassis/chassis.c) | 加载配平参考、位置轨迹积分、速度门控及参考分支 |
| [`lqr_gain.c`](../application/chassis/model/lqr_gain.c) / [`lqr_gain.h`](../application/chassis/model/lqr_gain.h) | K、输入和姿态插值，左右独立配平摆角接口 |
| [`lqr_ident_table.c`](../application/chassis/model/lqr_ident_table.c) / [`lqr_ident_table.h`](../application/chassis/model/lqr_ident_table.h) | 当前六节点 K、配平数据及配置宏 |
| [`identify_lqr_table.py`](../tools/chassis_model/identify_lqr_table.py) | 加载配平工作点、真实输出链线性化、整套 A/B 基底变换、静态回放检查及摩擦恢复 |
| [`solve_loaded_lqr_trim.py`](../tools/chassis_model/solve_loaded_lqr_trim.py) / [`solve_firmware_lqr_trim.py`](../tools/chassis_model/solve_firmware_lqr_trim.py) | 机械承重配平和 C 腿长环稳态配平 |
| [`output_host.py`](../tools/chassis_model/output_host.py) / [`balance_host.py`](../tools/chassis_model/balance_host.py) | 编译调用真实 C 输出、腿长和平衡模块，统一状态基底 |
| [`task_host.py`](../tools/chassis_model/task_host.py) | 抽取交接后的任务参考、支撑和限幅块 |
| [`validate_lqr_k_candidates.py`](../tools/chassis_model/validate_lqr_k_candidates.py) | 候选与默认入口验证、统计、结果文件和来源哈希 |
| [`write_firmware_lqr.py`](../tools/chassis_model/write_firmware_lqr.py) | 从设计 JSON 生成固件表及配置元数据 |
| [`test_physics_alignment.py`](../tools/chassis_model/test_physics_alignment.py) / [`test_balance_integral.py`](../tools/chassis_model/test_balance_integral.py) / [`test_task_host.py`](../tools/chassis_model/test_task_host.py) | 物理方向、配平输出、积分禁止和任务参考回归 |

前序模型对齐还修正了 `generate_model.py` 的质心与惯量坐标提取、左右腿几何采样，并更新相应模型数据和关节侧映射注释。当前 MuJoCo 内部几何与 C 映射有一致性检查，实体电机侧别、零位及真实动力学参数仍需独立核对。

## 5. 仿真验收

### 5.1 覆盖范围与门限

每项运行 15 s。平衡及输出映射周期为 1 ms，腿长环周期为 2 ms，MuJoCo 每周期执行 10 个 0.1 ms 子步。

| 验证组 | 场景 | 结果 |
|---|---|---|
| 六个设计节点 | 每点静止、双向 0.2/0.5/1.0 m/s 初速、双向 20 N 持续 100 ms 推扰、正负 2° pitch 扰动、双向 0.3 m/s 斜坡行驶停车 | 78/78 |
| 0.205、0.265 m 插值点 | 每点静止及双向 0.5/1.0 m/s 初速 | 10/10 |
| 升降腿 | 0.190→0.280 m、0.289→0.190 m，1～4 s 内线性变化 | 2/2 |
| 导出后的默认入口 | 0.19 m 四项、0.289 m 三项 | 7/7 |

通过门限包括最后 1 s 的最大速度小于 0.03 m/s、摆角误差小于 0.05 rad、角速度小于 0.05 rad/s、yaw 误差小于 0.05 rad，最终位置误差小于 0.1 m，双轮接触比例大于 99%，且全程满足状态边界。

活动 C/h 与选中候选逐字节一致。默认入口复测每项去掉候选名称后，与完整矩阵的对应结果逐字段完全一致。

### 5.2 双向减速与回位

0.19 m 腿长的初速场景有以下表现。世界系共同腿摆按 `mean(swing_l,swing_r)-pitch` 计算，负值对应轮落点位于髋前。

| 量 | 初速 +1 m/s | 初速 −1 m/s |
|---|---|---|
| 0.75 s 速度 | +0.617 m/s | −0.616 m/s |
| 0.75 s 世界系共同腿摆 | −0.207 rad | +0.195 rad |
| 首次达到 `abs(v)≤0.03 m/s` | 约 1.32 s | 约 1.33 s |
| 此时距初始参考点位移 | 约 +0.832 m | 约 −0.831 m |

之后位置保持会带动车回到初始参考点，出现约 0.13 m/s 的反向回位速度，验收依据为末段收敛状态。0.3 m/s 行驶指令的速度峰值约为 0.41 m/s，跟踪超调仍有改善空间。

### 5.3 输出与接触

90 项中的轮矩绝对峰值为 1.570 N·m，虚拟腿矩峰值为 11.500 N·m，电机命令峰值为 34.260 N·m，pitch 峰值为 0.0835 rad。轮矩 ±3 N·m 饱和比例为 0。此前“腿矩触及 ±12 N·m”的描述已根据最终候选统计更正。

高位 1 m/s 制动仍有短暂轮地接触丢失，最低双轮接触比例为 99.24%。该动态已记录在通过结果中。

## 6. 验证命令与证据位置

在仓库根目录运行回归检查。

```bash
python3 -m unittest discover -s tools/chassis_model -p 'test_*.py'
```

共 27 项通过，包含物理对齐 10 项、积分 7 项、任务参考 7 项、交接 3 项。Python 语法检查和 `git diff --check` 也已通过。

使用本机工具链编译。

```bash
make -j8 GCC_PATH=/opt/st/stm32cubeide_1.19.0/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.linux64_1.0.0.202410170706/tools/bin
```

构建成功，生成 `build/Basic_Framework_MC02.elf/.hex/.bin`。编译保留 recover 变量未使用和 RWX LOAD segment 警告，AXISRAM2 使用率为 96.84%。

复现最高腿位的全部 13 项候选验证。

```bash
python3 tools/chassis_model/validate_lqr_k_candidates.py \
  --gain-table tools/chassis_model/k_tuning_20261209/scheduled_pos200_yaw2000_swing300 \
  --loaded-trim tools/chassis_model/k_tuning_20261209/firmware_trim_289.npz \
  --length .289 --task --integral --cold-leg --duration 15 \
  --scenarios rest forward_0p2 backward_0p2 forward_push_20N backward_push_20N \
    pitch_plus_2deg pitch_minus_2deg forward_drive_stop backward_drive_stop \
    forward_0p5 backward_0p5 forward_1p0 backward_1p0 \
  --output-prefix /tmp/lqr_selected_L289
```

`--integral` 表示调用方请求，当前候选表的附加积分实际启用比例为 0。闭环冷启动由 `--cold-leg` 指定。

设计 A/B、K、配平与来源元数据保存在 [`scheduled_pos200_yaw2000_swing300.json`](../tools/chassis_model/k_tuning_20261209/scheduled_pos200_yaw2000_swing300.json)。验收文件与失败对照位于 `tools/chassis_model/k_tuning_20261209/`，命名及分节点统计见 [验证报告](../tools/chassis_model/k_tuning_20261209/REPORT.md)。

## 7. 剩余验证事项

当前初速验证覆盖 ±1 m/s，使用理想状态，模型约束滚转与横向自由度。交接后的所选任务块参与了验证，完整起身、状态估计误差、执行器延迟以及实车质量、惯量、质心和摩擦偏差仍待验证。

后续仿真重点包括高位接触丢失、行驶速度超调，以及模型参数和执行延迟变化下的稳定性。实车适配需要结合当前电机侧别、零位、静态配平输入和姿态参考核实。DM 离线按用户说明记为人工断电。
