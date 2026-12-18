# 中州烛龙战队 · 2027 步兵轮腿

本项目由**中州烛龙战队**基于原框架修改，用于 2027 赛季 RoboMaster 步兵机器人的底盘（轮腿）控制。

---

## 项目起源

本框架基于 [NCHU 南昌航空大学洪鹰战队](https://gitee.com/LitzJ/basic_framework_mc02) 的开源代码改造而来，同时参考了 [湖南大学跃鹿战队](https://gitee.com/hnuyuelurm/basic_framework) 的基础框架设计。感谢他们的开源贡献。

## 开发环境

| 工具 | 说明 |
|------|------|
| STM32CubeMX | 硬件配置与代码生成 |
| VSCode | 主力编辑器 |
| Ozone | 调试工具 |
| Makefile + arm-none-eabi-gcc | 编译工具链（GNU Arm Embedded Toolchain，已验证 14.3 版本） |

开发流参考：[湖南大学基础框架教学](https://gitee.com/hnuyuelurm/basic_framework)

```bash
make -j8    # 产物: build/Basic_Framework_MC02.elf / .hex / .bin
```

## 代码架构

### 总体分层

系统目前按“下位机实时控制 + 上位机慢环计算”组织：

- **STM32 底盘板**（默认 `CHASSIS_BOARD`，`robot_def.h` 切换 `GIMBAL_BOARD` 可编译云台板固件）
  - 1 kHz 硬实时控制：传感器快照、状态估计、状态机、LQR+LESO、腿长环、输出映射和保护；
  - 直接管理 CAN1（腿部 DM）、CAN2（上下板通信）、CAN3（轮毂 M3508 + 超级电容）、USB 调试和遥测。
- **RK3568 Linux 端**（`application/chassis/rk3568_linux_code/`）
  - `leg_mpc/`：100 Hz 线性 MPC，统一控制车身高度 H 和横滚角，输出左右腿支撑力；
  - `power_ident/`：6 项功率模型的在线遗忘 RLS + 半持久化双槽存储；
  - `RS485_STM32_RK3568_PROTOCOL.md`：STM32 ↔ RK3568 的 RS485 半双工协议与通信窗口设计。
- **STM32 ↔ RK3568**
  - 计划通过 RS485 共享串口传输 MPC 状态/力矩和功率遥测/模型；
  - 当前固件尚未接入 RS485 底层收发，且 `CHASSIS_POWER_LIMIT_ENABLE=0`，实际运行默认使用原有本地腿长环/LQR 控制；
  - `mpc_force_link` 已实现窗口超时/非法帧退化：没有有效 MPC 帧或超过应答窗口时自动保持本地腿长环输出。

### 目录结构

```text
application/chassis/
├── chassis/                  # ChassisInit / ChassisTask 1 kHz 调度入口
├── common/                   # chassis_def.h / chassis_config.h / chassis_internal.h
├── chassis_comm/             # 上下板 CAN 协议、命令合并
├── chassis_estimate/         # 控制上下文传感器填充与估计入口
├── chassis_detect/           # 触地/异常检测汇总
├── chassis_guard/            # 摆角/腿长越界保护
├── chassis_feedback/         # 反馈、UI、遥测、轮速统计
├── chassis_power_control/    # UI/消息兼容入口（旧电流反解已废弃）
├── balance_task/
│   ├── balance_control/      # 10 态 LQR + LESO + 辅助积分
│   ├── leg_length_ctrl/      # 腿长 PID、重力前馈、气弹簧补偿、阻尼
│   ├── leg_gravity_ff/       # 五连杆腿重力前馈
│   ├── gas_spring/           # 气弹簧等效力/力矩
│   ├── output_map/           # 虚拟力/力矩 -> 关节力矩、解耦与限幅
│   ├── standup_handover/     # 起身交接与输出缓交
│   ├── swing_feedforward/    # 摆腿前馈与速度整形
│   ├── anti_flip/            # 防翻、LTR、航向降额
│   ├── longitudinal/         # 纵向轨迹控制
│   ├── reference/            # 参考生成
│   └── mpc_force_link/       # MPC 力应答窗口监视与退化回腿长环
├── state_machine/
│   ├── fsm_core/             # 三层状态机调度、事件与优先级仲裁
│   ├── fsm_power/            # Dead / Resurrection / Working
│   ├── fsm_mature/           # MATURE 稳态平衡流程
│   ├── fsm_recovery/         # 倒地恢复 / 起身
│   ├── fsm_jump/             # 主动跳跃
│   ├── fsm_flight/           # 被动腾空
│   ├── fsm_step/             # 上台阶
│   └── work_mode/            # Depart / Follow / Gyro
├── sense_algorithm/
│   ├── sensor_snapshot/      # IMU/电机/超电原始快照
│   ├── chassis_estimator/    # 十维状态与支撑力估计
│   ├── joint_calibration/    # DM 编码器与主动关节标定
│   ├── joint_state/          # 编码器 -> 虚拟腿状态
│   ├── wheel_odometry/       # 轮速补偿与里程
│   ├── imu_attitude/         # IMU 姿态
│   ├── speed_kf/             # 速度卡尔曼
│   ├── support_force/        # 支撑力估计
│   ├── contact_detect/       # 触地检测
│   ├── fault_detect/         # 故障分级
│   ├── slip_observer/        # 打滑观测
│   ├── liftoff_knn/          # 离地 KNN 特征
│   ├── step_detect/          # 台阶检测
│   ├── jump_window/          # 起跳窗口
│   └── cross_bank/           # 过坎检测
├── model/
│   ├── leg_kinematics/       # 五连杆正逆运动学/雅可比
│   ├── leg_geometry/         # 腿几何 poly3
│   ├── chassis_model/        # 拉格朗日模型
│   ├── lqr_gain/             # 腿长调度 K/u_d 插值
│   ├── lqr_ident_table/      # 生成的 LQR/LESO 表
│   └── model_generated/      # 生成的模型参数/表
├── power/
│   ├── power_model/          # 6/12 项功率模型（占位系数）
│   └── power_limit/          # 可用功率、lambda 降额、RK 模型看门狗
├── chassis_debug/
│   ├── chassis_debug/        # USB/调试协议
│   └── chassis_debug_usb/
└── rk3568_linux_code/
    ├── leg_mpc/              # RK3568 LMPC（C++17 + CMake）
    ├── power_ident/          # RK3568 在线功率辨识（RLS + 半持久化）
    └── RS485_STM32_RK3568_PROTOCOL.md
```

每个模块的 `.c/.h` 都放在同名文件夹内；Makefile 会自动把 `application/chassis` 下模块目录加入头文件搜索路径。

### 底盘控制数据流

`ChassisTask()` 以 1 kHz 运行，按以下顺序组织：

1. `ChassisEstimate_Update()`：采集传感器快照，执行五连杆运动学、轮速/速度 KF、支撑力估计；
2. `ChassisGuard_Update()` + `ChassisDetect_Update()`：越界保护与触地/故障/过坎检测；
3. `WorkMode_Update()`：生成航向/工作模式参考；
4. `ChassisPowerLimitUpdate()`（由 `CHASSIS_POWER_LIMIT_ENABLE` 控制，当前关闭）：速度指令层功率降额；
5. `FsmCore_Step()`：按电源/模式状态机执行：
   - `fsm_mature`：指令整形 -> 防翻/摆角降权 -> 位置/俯仰/摆角参考 -> 腿长环 `LegLengthCtrl_Update()` -> LQR+LESO `BalanceControl_Update()` -> 交接 blend/限幅；
   - `fsm_recovery`：倒地恢复/起身阶段；
6. `MpcForceLink_Update()`：检查 MPC 力应答窗口；仅当有效且新鲜时覆盖腿长环输出，否则保持腿长环结果；
7. `OutputMap_Apply/ApplyRotary()`：虚拟力/力矩通过雅可比映射成关节力矩，轮矩直通，执行关节/轮矩限幅；
8. `ChassisFeedback_Publish()`：发布反馈、UI、VOFA/USB 调试和上下板 CAN 状态。

### RK3568 模块

- **`leg_mpc`**
  - 状态：`[roll, roll_rate, height, height_rate]`
  - 输入：左右支撑力相对平衡力 `M*g/2` 的偏差
  - 100 Hz、`N=15` 预测窗口，约束为力上下限与每步变化率
  - 输出：`force_left / force_right`，供 STM32 接入 `mpc_force_link`
- **`power_ident`**
  - 6 项模型：`P = c0 + c5|v| + c6|omega| + c7v^2 + c8omega^2 + c11|v*omega|`
  - 带遗忘因子 RLS、低激励门控、异常新息门控、滚动 RMSE 回退、非负发布系数
  - 半持久化：双槽文件 + CRC32 + `fsync/rename` 原子写，`config_hash` 校验
  - 与 RS485 `POWER_TELEM` / `POWER_MODEL` 对应

### 构建和测试

```bash
# STM32 固件
make -j8 GCC_PATH=/home/yeht/arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi/bin

# 主要 host 回归
python3 -m pytest -q tools/chassis_model/test_power_limit.py \
    tools/chassis_model/test_mpc_force_link.py \
    tools/chassis_model/test_leso.py \
    tools/chassis_model/test_balance_integral.py \
    tools/chassis_model/test_task_host.py \
    tools/chassis_model/test_physics_alignment.py \
    tools/chassis_model/test_fsm_host.py \
    tools/chassis_model/test_recovery_scene.py \
    tools/chassis_model/test_standup_handover.py

# RK3568 leg_mpc
cmake -S application/chassis/rk3568_linux_code/leg_mpc -B /tmp/leg_mpc_build
cmake --build /tmp/leg_mpc_build -j4

# RK3568 power_ident
cmake -S application/chassis/rk3568_linux_code/power_ident -B /tmp/power_ident_build
cmake --build /tmp/power_ident_build -j4
```

## 新增功能

### 当前底盘状态

- **代码架构**：底盘代码已调整为分层结构，由底盘主任务协调控制流程，状态机、平衡控制、状态估计、输出映射和保护逻辑分别组织在独立模块中。
- **LQR 验证中**：十维 LQR、腿长增益调度及 MuJoCo/固件物理方向对齐仍在仿真与台架验证，参数和整车接管效果尚未完成实车验收。
- **台架起身目标**：当前固件目标为 190 mm 竖直投影高度 `h = l·cos(θ)`，该目标不表示最终腿长为 190 mm。

### 强化学习训练

- **phase2 平衡 Gymnasium 环境**：使用当前 CAD/MJCF 腿模型与本地 STL 资产，提供轮矩和虚拟髋矩动作、姿态/腿长/速度观测及 PPO 入门脚本。任务范围、依赖安装和仿真边界见 [RL 训练说明](tools/chassis_model/rl_training/README.md)。
- **可迁移训练包**：从当前工作树打包源码、模型资产和校验清单：`python3 tools/chassis_model/package_rl_environment.py`。

### 轮腿底盘

- **串联腿（相似五连杆）**：双腿独立变长，虚拟腿长/摆角由二维五次多项式正解与逆解，左右腿按 MJCF 分别标定；腿长环使用位置 PID、重力前馈、阻尼和起身突破力，抬升速度环保留为可选功能，默认关闭。
- **十维 LQR 平衡**：状态 `[s, s_dot, phi, phi_dot, theta_l, theta_l_dot, theta_r, theta_r_dot, theta_b, theta_b_dot]`，按腿长调度增益。当前增益表、模型与实车方向及完整起身接管仍在验证，验收状态见 [底盘交接记录](application/chassis/HANDOVER.md)。
- **起立 → 交接 → 平衡**：起立阶段腿长/摆角独立控制，双轮承重且姿态满足后以 300 ms 五次 smoothstep 软交接给 LQR；交接期带速度误差钳位与输出斜率限制，避免接管冲击。
- **解析模型生成链**：`tools/chassis_model/generate_model.py` 从 MJCF 扫描生成腿几何 poly3、质量/惯量、拉格朗日质量矩阵、十阶线性模型与静态前馈，公式与代码对照见 [doc/中州烛龙串联腿公式轨道.md](doc/中州烛龙串联腿公式轨道.md)。
- **虚拟力 → 关节力矩**：雅可比转置映射 + `k(l)` 腿长/摆角解耦补偿 + Stribeck 摩擦前馈，含过死点/关节限位保护；轮矩软件限 ±3 N·m、腿矩 ±12 N·m、关节 ±40 N·m。
- **状态估计**：虚拟腿正/逆运动学（含雅可比）、轮速 + IMU 卡尔曼滤波（速度与加速度零偏）、支撑力/触地/滑移观测。
- **保护与恢复**：腿长/摆角/关节域越界保护、异常分级、过死点自动恢复、稳态积分抗饱和与速度/俯仰误差钳位。
- **滚转与防翻**：独立滚转 PID 输出左右腿长差；防翻限速基于速度—角速度乘积与实测载荷转移。
- **分层状态机**：电源 / Mature / Recovery / Jump / Flight / 上台阶 / 过坎子状态机，检测、事件生成与优先级仲裁分离。
- **诊断日志**：AXI SRAM2 中 1 kHz × 20 通道 × 2.4 s 环形缓冲，故障自动冻结，可用 J-Link `savebin` 导出。

### 通用

- **通信 Buffer**：消除电控与视觉通信时因缺少时间戳导致的相位差，可保存变量 0~20 个周期的历史数据
- **功率限制**：已实现文档式 6 项功率模型、可用功率和降额系数 λ 及 RK 模型看门狗；当前 `CHASSIS_POWER_LIMIT_ENABLE=0` 暂未启用，待实车辨识系数后再打开。
