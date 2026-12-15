# 底盘台架检查清单

> 适用固件：`application/chassis` 新调度（1 kHz 估计/状态机，200 Hz 检测）
> 当前源码默认 `CHASSIS_CONTROL_ENABLE = 1`、`CHASSIS_DEBUG_ENABLE = 1`、`chassis_balance_arm = 0`。进入 MATURE 后，未 arm 时调试驻车保持仍会给腿部输出小力矩；功率限制未接入。

## 推荐台架测试方式（先看这一节）

**核心原则：分三层，先只读、再单执行器开环、最后闭环；每一步只动一个变量。**

### 工具
- USB 虚拟串口：看 `S/L/D` 遥测，发 `vx,az`
- J-Link/SWD：watch `chassis.ctx`、`chassis.estimator`、`chassis.detect`、`chassis.fsm`、`chassis.virtual_input`
- USB-CAN 分析仪（强烈建议）：抓 CAN1/CAN3，核对 DM 反馈、轮反馈、超电帧
- 限流电源 + 物理急停/断电开关 + 泡沫垫 + 机械限位

### 三层顺序

1. **只读层（不输出任何力矩）**
   `CHASSIS_CONTROL_ENABLE = 0`，架空。
   - 验 CAN、编码器、标定、IMU、估计、检测、FSM
   - 只看 USB 遥测和 J-Link，不动电机

2. **单执行器开环层（建议临时加 USB 调试命令）**
   在 `master_process` 里加一组测试命令，避免反复改代码烧录：
   ```text
   E,0/1                  # 急停/解除
   C,0/1                  # 控制总开关（运行时）
   T,<motor>,<Nm>,<ms>    # 单电机直接力矩, 100~200ms 自动归零
   ```
   - wheel 0/1 = 左/右，DM 2..5 = ID1..ID4
   - 每条 `T` 命令必须带超时，超时自动 0 力矩
   - 一次只动一个电机，力矩从 0.2~0.5 N·m 开始

3. **闭环层**
   - 先腿长环：轮子禁用，`ref.leg_len` ±5 mm
   - 再轮子速度环：腿锁住/禁用，USB 发 `0.1,0`
   - 最后整机 LQR：架空、力矩限幅临时降到 ±2 N·m，USB 小指令 + 手推扰动
   - 全部通过后再落地，低速、系安全绳

### 安全功能现状
- [x] USB `E,1` 急停：已接入 `chassis.host_cmd->estop`，锁存并让 FSM 进入 `DEAD`
- [ ] 直接力矩命令看门狗：USB 断线/停止发送后 100~200 ms 内自动 0 力矩（尚未实现；
      只在未启用输出、未进入其它调试输出时才由 `MotorSafeHold` 兜底）

### 不建议的方式
- 一上来就用 `vx,az` 跑整机 LQR
- 直接手改 `CHASSIS_CONTROL_ENABLE=1` 且不降低力矩限幅
- 只靠串口打印判断方向（用 USB 遥测 + CAN 分析仪交叉验证）

## 0. 安全准备

- [ ] 整车架空：两个轮子离地，腿部悬空或机械限位，避免上电瞬间动作
- [ ] 电源限流（建议 ≤ 5 A），手边有急停/断电开关
- [ ] 确认 `CHASSIS_CONTROL_ENABLE` 仍为 **0**（[chassis.c](chassis.c)）
- [ ] 烧录前保存旧固件；准备 SWD/J-Link 和串口日志
- [ ] 第一次上电不要装弹、不要上负载

### 0.1 上电时序（重要）

每次复位后 **INIT 阶段约 10~12 s**（BMI088 `Calibrate_MPU_Offset` 最长 12 s，
期间中断关闭、`uwTick` 几乎不动），这段时间：

- CAN 尚未初始化，所有电机/IMU 计数都是 0，属正常
- 约 12 s 后 `uwTick` 开始正常增长，CAN、USB、1 kHz 任务才陆续启动

> 判断“没数据”之前，先确认 `uwTick > 13000`，否则只是还在标定。

### 0.2 新增的调试符号（Ozone watch）

| 符号 | 含义 |
|---|---|
| `can_busoff_count[0..2]` | CAN1/2/3 的 bus-off 自动恢复次数，正常应保持 0 或很小 |
| `can_busoff_last_ms` | 最近一次 bus-off 恢复时间 |
| `dmimu_sample` | DM-IMU 数据与通信统计 |
| `dmimu_ack_map[]` | 每条配置命令最近一次 ACK 码（0=成功） |

CAN 已加 **bus-off 自动恢复**：总线无人应答时控制器会自行恢复，不再需要复位板子；
但 `can_busoff_count` 持续增长说明总线上有设备没上电/没接线。

## 1. 上电与总线

### CAN1（DM 关节）
- [ ] 4 个 DM 电机 CAN ID：**5 / 6 / 7 / 8**
- [ ] 反馈 ID：**21 / 22 / 23 / 24**，1 Mbps
- [ ] 每个电机 `feedback_online == 1`，`feedback_count` 持续增长
- [ ] 无 `feedback_timeout` 告警

### CAN3（轮毂 + DM-IMU + 超电）
- [ ] M3508 ID1=左轮、ID2=右轮，反馈 `0x201/0x202`，`DaemonIsOnline == 1`
- [ ] DM-IMU：请求 `0x52`，数据/ACK `0x50`，1 Mbps
  - 模块在上位机里配置为 **CAN 主动上报 2 ms**；固件为**纯接收**，不发请求
  - `dmimu_sample.accel/gyro/euler_count` 应各约 **500 Hz** 增长
  - 温控开启时，模块温度稳定前（目标 ±0.5 ℃ 持续 10 s）**不会输出数据**，属正常
  - 若长时间为 0：检查通信类型=CAN、CAN 通道主动上报开关、温控状态、MST ID=0x50
- [ ] 超电：**当前台架未接入，跳过**；固件离线时不会发 `0x2C8`，不会因此产生 bus-off
      - 接入后再验：`0x2C7`/`0x2C9` 周期收到、`get_supercap_online_state()==1`
- [ ] `can_busoff_count[2] == 0`（CAN3 无应答节点会被自动恢复，但计数会涨）

> 门控说明：DJI 组内无电机在线时**不发** 0x200；超电离线时**不发** 0x2C8。
> 这样单测某个设备时，未上电的设备不会把总线打进 bus-off。

### CAN2
- [ ] 上下位机 CANComm 正常（如暂时没有云台板，可忽略）

## 1.5 USB 上位机通信（master_process 简化版）

板级切换：`robot_def.h` 里定义 `CHASSIS_BOARD` 或 `GIMBAL_BOARD`，重新编译。

### 底盘板（CHASSIS_BOARD）
- [ ] USB 枚举为虚拟串口（`lsusb` 出现 `0483:5740`，`/dev/ttyACM*`）
      - 若未枚举：USB 只接 J-Link 时板子可能没上主电源；确认 USB-C 线直连主机、
        内核 `cdc_acm` 已加载；当前已加入 `HAL_PWREx_EnableUSBReg()` 和加大默认任务栈
      - 未枚举时不影响电机/CAN 台架测试，可用 J-Link 直接 watch 变量
- [ ] `ChassisInit()` 调用 `VisionInit()`，`ChassisTask()` 1 kHz 调用 `VisionProcess()`，100 Hz 调用 `VisionSend()`
- [ ] 上位机发送 `vx,az\n`（vx ±2 m/s，az ±10 rad/s）
- [ ] 上位机发送 `E,1` 急停 / `E,0` 解除；急停锁存，状态机进入 `DEAD`
- [ ] 收到 `S` 行：`S,now,mode,valid,fault,estop,s,sdot,phi,pitch,roll`（角度 mrad）
- [ ] 收到 `L` 行：腿长/摆角/速度（mm 或 mrad）
- [ ] 收到 `D` 行：trust、左右支持力、ltr、左轮力矩
- [ ] 500 ms 无有效命令后 `vx/az` 归零（`VisionProcess` 超时）
- [ ] 检查 `trust`、`mode`、`fault` 与台架状态一致

> **USB 控制链路**（无云台板时）：
> `vx/az` -> `ctx.ref.speed_ref` / `ctx.ref.yaw_rate_ref`
> -> `BalanceControl` LQR -> `OutputMap`
>
> 当前源码默认 `CHASSIS_CONTROL_ENABLE = 1`。起身/LQR 仍需 `B,1` arm；未 arm 时调试驻车保持可能输出腿部保持力矩。只读检查应显式把控制开关设为 0。
>
> 示例：

```text
E,1        # 急停 (锁存)
E,0        # 解除急停
0,0        # 停
0.5,0      # 前向 0.5 m/s
0,0.5      # 航向角速度 +0.5 rad/s
```

> 只有在 `MATURE` 且 4 个 DM 在线时才输出力矩。

### 云台板（GIMBAL_BOARD）
- [ ] `RobotCMDInit()` 调用 `VisionInit()`
- [ ] 上位机发送 `yaw,pitch[,fire]\n`
- [ ] 收到 `GIM` 行：yaw/pitch/roll（mrad）
- [ ] 收到 `VIS` 行：接收到的 yaw/pitch/fire
- [ ] `robot_cmd.c` 的视觉模式/发射逻辑照常工作

> 简化后 `master_process` 不再包含 RFID、语音 TTS、BMI088 诊断和 UART 视觉分支；
> 只保留 USB VCP 的接收/发送。

## 2. 腿部编码器与标定

### 2.1 标定姿态
把腿摆到 **水平、l = 0.330 m**（髋→轮心）姿态，读取 4 个 DM 原始角度：

| 电机 | 期望值（2026-12-02 实测） |
|---|---:|
| ID1 | 0.304643 rad |
| ID2 | −0.972126 rad |
| ID3 | −1.525330 rad |
| ID4 | 0.352674 rad |

- [ ] 4 个值误差在 ±0.02 rad 内
- [ ] `JointCalibration_MotorToActive` 输出约：
      `[3.8329, 2.2872, -2.4503, 2.2464]`
- [ ] `LegKinematics_Forward` 输出：
      - 左腿 `l ≈ 0.3301 m, θ ≈ -90.0°`
      - 右腿 `l ≈ 0.3302 m, θ ≈ -90.0°`

### 2.2 方向与符号
- [ ] 腿向后摆（髋前移）→ **θ 增大**（正）
- [ ] 腿向前摆（髋后移）→ **θ 减小**（负）
- [ ] 左右腿使用同一符号，不额外取反
- [ ] `l` 在 **0.167~0.330 m** 内；超出时 `ChassisModel_Update` 会钳位/置无效

### 2.3 关节力矩映射
- [ ] 手动给一个小的正向 `M_theta`，腿应向后摆
- [ ] 正向 `F_l` 应伸腿（腿长增加）
- [ ] `JointCalibration_MotorToActiveForce` 与 `ActiveToMotorForce` 往返一致

## 3. 轮子方向与轮速

### 3.1 编码器方向
架空，用手向前转左轮：

- [ ] 左轮原始 `speed_aps` 为负，乘 `WHEEL_DIR_SIGN_LEFT = -1` 后为正
- [ ] 右轮原始 `speed_aps` 为正，乘 `+1` 后为正
- [ ] `WheelOdometry` 输出 `left ≈ right ≈ R_w · ω`（前向为正）

### 3.2 轮速补偿
- [ ] 机体 yaw 旋转时，左右轮换算速度差 ≈ `yaw_rate × 0.4084 m`
- [ ] 腿伸缩/摆腿时，`relative` 项能补偿轮心速度
- [ ] `leg_end` 与 `leg_end_acc` 方向合理（此项需推车确认）

### 3.3 轮子力矩方向
- [ ] `CHASSIS_CONTROL_ENABLE` 仍为 0 时，轮子不输出
- [ ] 临时测试（单轮、小力矩）：正 `T_wl` 应产生左轮向前力矩
- [ ] 正 `T_wr` 应产生右轮向前力矩

## 4. IMU

- [ ] INS（BMI088 + QuaternionEKF）`Roll/Pitch/Yaw` 有效
- [ ] `IMUState_t.valid == 1`
- [ ] 静止时 `accel_n[2] ≈ 0`（重力已扣）
- [ ] 断开/遮挡 INS 后，DM-IMU 自动接管，`valid` 保持 1
- [ ] 杆臂当前为 **0**；DM-IMU 偏移也为 0

## 5. 估计层

### 5.1 静止
- [ ] `estimator.valid == 1`
- [ ] `trust` 在 0.15 s warmup 后接近 1
- [ ] `s_dot ≈ 0`，`s` 不漂移
- [ ] `theta_l/theta_r` 与腿实际角度一致
- [ ] `support.force[0/1]` 方向为正，数值约在单腿静态载荷附近
      （`(m_leg + m_wheel + 0.5 m_b)g ≈ 80 N`，允许标定误差）
- [ ] `support.ltr` 在 [-1,1]，左右接近 0

### 5.2 推车/滑移
- [ ] 推车前进：`s_dot` 与轮速方向一致，符号为前向正
- [ ] 抬起一侧轮子空转：该侧 `wheel_online` 正常但 `trust` 下降
- [ ] 两轮同时悬空：`need_flight=1`，KF 进入惯性递推
- [ ] 落地后 `trust` 恢复，`need_flight` 清 0

## 6. 检测层（200 Hz）

### 触地/离地
- [ ] 抬起一条腿 >20 ms：`detect.need_flight=1`
- [ ] 放下后腿速反向/峰值回落：`on_ground=1`，`need_flight=0`
- [ ] 两腿都在地面时 `need_flight=0`

### 异常
- [ ] 手动倾斜 >45°：`fault` 进入 `WARN`/`DANGEROUS`
- [ ] 急停命令：`fault`/`estop` 立即 `DEAD`
- [ ] 恢复后计数能回落

### 台阶/跳跃/过坎
- [ ] 当前 `s_ref/distance/switch` 仍为 0，**不会触发**（属预期）
- [ ] 后续接测距/命令后，再验证 `need_step/need_jump/cross_bank`

## 7. 状态机

- [ ] 上电：六电机在线且 IMU 有效后 `DEAD → RESURRECTION`；连续健康 100 ms 后恢复工作，默认配置先进入 `RECOVERY`，完成后再到 `MATURE`。跨拍计时，不阻塞等待
- [ ] 六电机任一个未在线时停留在 `DEAD`
- [ ] 急停/异常：立即 `DEAD`，电机停止
- [ ] `need_flight=1`：`MATURE → FLIGHT`
- [ ] 两腿触地/超时：`FLIGHT → RETURN → MATURE`
- [ ] `need_flight` 未清 0 时会反复进 Flight（检查接触检测）

## 8. Mature 控制（确认以上全部通过后再做）

### 8.1 确认控制配置
- [ ] 核对实际编译使用的 `CHASSIS_CONTROL_ENABLE`。当前源码默认值为 `1`
- [ ] 起身/LQR 需通过 `B,1` arm；未 arm 时调试驻车保持仍可能输出腿部保持力矩
- [ ] 建议先把 `JOINT_TORQUE_MAX`、轮 ±6 N·m 临时调小（如关节 ±5 N·m），限流电源

### 8.2 中性点检查（l = 0.25 m，姿态水平）
- [ ] `BalanceControl` 输出约：
      `U ≈ [0.0012, 0.0012, 0.7913, 0.7913] N·m`
- [ ] `LegLengthCtrl` 输出 `F_l` 约等于重力前馈（≈80 N/腿）
- [ ] 轮子不持续加速；手轻推能感到回正趋势

### 8.3 误差响应符号
- [ ] 俯仰 +0.05 rad、速度 0.2 m/s 时，输出应约为：
      `[1.52, 0.37, 1.56, 3.15] N·m`（方向供参考）
- [ ] 正向俯仰误差时，轮子力矩方向应使机体回正
- [ ] 摆角误差方向与 LQR 输出一致

### 8.4 腿长环
- [ ] 把 `ref.leg_len` 增加 0.01 m：腿应缓慢伸长
- [ ] 减小 0.01 m：腿应收腿
- [ ] 无高频抖动；如有，降低 `Kd` 或提高滤波

### 8.5 输出链
- [ ] 正 `F_l` → 伸腿，正 `M_theta` → 后摆
- [ ] 关节力矩不超过 ±40 N·m
- [ ] 轮子方向与第 3.3 节一致
- [ ] 急停/离开 Mature 后 1 拍内 `MotorSafeHold` 生效

## 9. 日志与验收

- [ ] 1 kHz 底盘任务执行时间 < 1 ms（日志无 `CHASSIS Task is being DELAY`）
- [ ] CAN1 负载 < 70%（4×DM 500 Hz + 反馈）
- [ ] CAN3 负载 < 70%（2×M3508 + DM-IMU + 超电）
- [ ] 连续运行 10 min，无 NaN、无 `valid=0`、无异常升级
- [ ] 记录：`U_d`、`trust`、`support`、`fault`、FSM 模式

## 10. 常见问题

| 现象 | 检查 |
|---|---|
| 4 个 DM 全部离线 | CAN1 终端电阻、ID 5–8、1 Mbps、DM 使能/模式 |
| 轮子不转 | `WHEEL_DIR_SIGN`、`DJIMotorSetTorque`、`MOTOR_POWER`、反馈超时 |
| 腿长一直 0 | 编码器标定、`JointCalibration` 输入、CAN 反馈 |
| 模型 `valid=0` | 腿长是否在 0.167–0.330 m |
| 控制没输出 | `CHASSIS_CONTROL_ENABLE`、FSM 是否 Mature、`estimator.valid` |
| 电机被停 | `MotorSafeHold` 每拍触发（控制未使能或模式不是 Mature） |
| 超电无数据 | `0x2C7/0x2C9` 接线、1 Mbps、`SuperCapInit(&hcan3)` |
| 状态机不离开 DEAD | IMU 无效或 4 个 DM 未全部在线 |
