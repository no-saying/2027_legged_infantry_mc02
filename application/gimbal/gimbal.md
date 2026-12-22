# gimbal —— 云台 LQR + 力控框架

> 目标：用**统一的 LQR + 计算力矩（力控）内环**替换现有手调 PID，
> 让**自瞄（轨迹跟踪）**与**遥控（角度镇定）**共用同一条内环，只在"参考怎么来"上有区别。
> 详细理论推导见 `doc/gimbal/云台控制方法及推导.md`。

---

## 0. 一句话架构

```
参考生成（分模式）                    统一内环（两模式共用）
  自瞄: 上位机轨迹 (θ,θ̇,θ̈) ─┐
  遥控: 摇杆角度 (θ)         ─┴─▶ ① IK(基座姿态补偿) ─▶ ② LQR + 计算力矩 ─▶ ③ DM4310 力矩(MIT)
```

- **① 运动学 IK**：基座姿态（`0x311`）+ 目标方向 → 关节角，抵消基座振荡、解耦 yaw/pitch。
- **② 动力学层**：计算力矩前馈（重力/摩擦/加速度）+ LQR 反馈（最优增益），输出力矩 τ。
- **③ 力控**：τ → DM4310 MIT 模式力矩指令（底盘腿已在用同一 DM 力矩模块）。

两模式唯一差别：**参考来源**（自瞄给全轨迹，遥控给目标角）。内环完全一致，这就是"优雅"。

---

## 1. 目录结构（对齐底盘形式）

```
application/gimbal/
├── gimbal.md              本框架文档          （← chassis.md）
├── gimbal.h/.c            应用 API/任务编排     （← chassis.h/.c）
├── gimbal_config.h        整车参数(周期/惯量/增益/电机ID/TODO)  （← chassis_config.h）
├── gimbal_def.h           状态/枚举/常量        （← chassis_def.h）
├── gimbal_internal.h      上下文结构体          （← chassis_internal.h）
├── gimbal_comm.h/.c       上位机+底盘 CAN 通信   （← chassis_comm.c/h）
├── gimbal_estimate.h/.c   估计编排              （← chassis_estimate.c/h）
├── gimbal_feedback.h/.c   反馈发布              （← chassis_feedback.c/h）
├── gimbal_guard.h/.c      安全保护              （← chassis_guard.c/h）
├── model/
│   ├── gimbal_model.h/.c   正/逆动力学 + IK       （← model/chassis_model.c/h + leg_kinematics.c/h）
│   ├── lqr_gain.h/.c       LQR 增益(离线算出)    （← model/lqr_gain.c/h）
│   └── lqr_ident_table.h/.c 系统辨识参数 J/B/Fc   （← model/lqr_ident_table.c/h）
├── control/
│   ├── gimbal_control.h/.c LQR+计算力矩内环       （← balance_task/balance_control.c/h）
│   ├── reference.h/.c      参考生成(自瞄/遥控)    （← balance_task/reference.c/h）
│   ├── gravity_ff.h/.c     重力矩前馈            （← balance_task/leg_gravity_ff.c/h）
│   └── output_map.h/.c     τ → DM4310 力矩指令    （← balance_task/output_map.c/h）
├── sense_algorithm/
│   ├── joint_state.h/.c    DM4310 编码器/角速度   （← sense_algorithm/joint_state.c/h）
│   └── base_attitude.h/.c  基座姿态(0x311)       （← sense_algorithm/imu_attitude.c/h 对应物）
├── state_machine/
│   └── gimbal_mode.h/.c    模式切换(零力/陀螺/自由/导航/调试) （← state_machine/work_mode.c/h）
└── gimbal_debug/
    └── gimbal_debug.h/.c   USB 调试/录波          （← chassis_debug/chassis_debug.c/h）
```

> 无 `power/`：云台不做功率限制（那是底盘的事）。若以后需要可再补。

---

## 2. 数据流

```
上位机(自瞄)                     遥控器
  VisionToGimbal(θ,θ̇,θ̈)         yaw/pitch 目标角
        │                            │
        ▼                            ▼
   reference.c  ──▶ GimbalReference_t {yaw{p,v,a}, pitch{p,v,a}, source}
        │
        ▼
  ① model/gimbal_model.c  IK
       基座姿态四元数 q_base (云台 IMU + 编码器反解, 无欧拉角)
       目标方向(世界系) → 四元数旋转到基座系 → 球面 IK → 关节角轨迹
        │
        ▼
  ② control/gimbal_control.c   (LQR + 计算力矩)
       τ_ff = J·θ̈_des + B·θ̇_des + G(θ,base) + Fc
       τ_fb = J·( −k_pos·e − k_vel·ė )
       τ = τ_ff + τ_fb
        │
        ▼
  ③ control/output_map.c
       τ → DM4310 MIT 力矩指令 (torque_ref)
        │
        ▼
   DMMotorInstance (yaw/pitch)  ← modules/motor/DMmotor/
        │
        ▼
   sense_algorithm/joint_state.c  编码器/角速度 → GimbalState_t
        │
        └──▶ 反馈回 ② (LQR) + ① (IK 的 gimbal 端姿态)
```

---

## 3. 模块职责

| 模块 | 职责 | 对应底盘 |
|---|---|---|
| `gimbal_config.h` | 控制周期、J/B/Fc(TODO)、电机 ID(TODO)、转矩常数(TODO)、限位/限幅 | `chassis_config.h` |
| `gimbal_def.h` | `GimbalState_t`(yaw/pitch 角+角速度)、`GimbalReference_t`、`GimbalTorqueCmd_t`、`GimbalBaseAttitude_t`、枚举 | `chassis_def.h` |
| `gimbal_internal.h` | `GimbalContext`：电机指针/状态/参考/基座姿态/力矩指令/模式/保护 | `chassis_internal.h` |
| `gimbal_comm.c` | 上位机 `VisionToGimbal` 收 / `GimbalToVision` 发；底盘 `0x311` 收 | `chassis_comm.c` |
| `gimbal_estimate.c` | 编排 `joint_state` + `base_attitude` → `GimbalState_t` + 基座姿态 | `chassis_estimate.c` |
| `gimbal_feedback.c` | 发布云台反馈（`gimbal_feed`） | `chassis_feedback.c` |
| `gimbal_guard.c` | 安全：pitch 限位、超力矩、上位机/底盘失联超时、急停 | `chassis_guard.c` |
| `model/gimbal_model.c` | 正动力学(仿真)、逆动力学(计算力矩)、IK | `chassis_model.c`+`leg_kinematics.c` |
| `model/lqr_gain.c` | LQR 增益表（离线由脚本算出，同 `lqr_gain`） | `lqr_gain.c` |
| `model/lqr_ident_table.c` | 系统辨识参数 J/B/Fc（`TODO` 待标定） | `lqr_ident_table.c` |
| `control/gimbal_control.c` | **LQR + 计算力矩内环**（核心） | `balance_control.c` |
| `control/reference.c` | 参考生成：自瞄轨迹 vs 遥控角度 | `reference.c` |
| `control/gravity_ff.c` | 重力矩前馈（含基座倾角） | `leg_gravity_ff.c` |
| `control/output_map.c` | τ → DM4310 MIT 力矩指令（方向/限幅/转矩常数） | `output_map.c` |
| `sense_algorithm/joint_state.c` | DM4310 编码器→角度、角速度 | `joint_state.c` |
| `sense_algorithm/base_attitude.c` | `0x311` → 基座姿态（含 pitch_rate） | `imu_attitude.c` 对应物 |
| `state_machine/gimbal_mode.c` | 零力/陀螺/自由/导航/调试 模式切换 | `work_mode.c` |

---

## 4. 关键数据结构（见头文件）

- `GimbalState_t`：`{yaw, yaw_dot, pitch, pitch_dot}`（关节空间）。
- `GimbalReference_t`：每轴 `{pos, vel, acc}` + `source`（自瞄/遥控）。
- `GimbalTorqueCmd_t`：`{yaw, pitch}`（N·m）。
- `GimbalBaseAttitude_t`：`{q[4] (wxyz body→world), pitch, roll, yaw, pitch_dot}`；q 由云台 IMU 四元数 + 编码器反解，**控制计算只用 q**（避免欧拉角万向锁）；`pitch/roll/yaw` 保留仅作调试显示；`pitch_dot` 来自 `0x311` pitch_rate。

---

## 5. 控制律（核心，见 doc 推导）

单轴（yaw 或 pitch）刚体：`J·θ̈ + B·θ̇ + G(θ) + Fc(θ̇) = τ`

**计算力矩前馈 + LQR 反馈**：

```
τ = J·θ̈_des + B·θ̇_des + G(θ, base) + Fc        ← 前馈(已知扰动)
  + J·( −k_pos·(θ−θ_des) − k_vel·(θ̇−θ̇_des) )   ← LQR 反馈
```

闭环（模型精确）：`ë + k_vel·ė + k_pos·e = 0`，LQR 的 `k_pos/k_vel` 即最优 `ωn²/2ζωn`，取代手调 Kp/Kd。

**重力矩 `G(θ, base)`**：基座倾斜时重力方向在基座系里改变，须用 `0x311` 基座姿态把 `g_w` 转到基座系再求矩
（与底盘 `leg_gravity_ff` 同理）。yaw 轴在基座水平时重力矩≈0，基座倾角时也会出现分量。

---

## 6. 力控落地（DM4310）

- DM4310 用现有 `modules/motor/DMmotor/`，**原生 MIT 模式**（`DM_CTRL_MIT`：位置+速度+力矩+Kp+Kd）。
- 力控即：`output_map.c` 把 τ 写成 `motor->torque_ref`，与底盘腿同一套力矩通路。
- 需要：DM4310 转矩常数（`TODO`，查 datasheet / 对照腿电机配置）+ 电机 CAN ID（`TODO` 你待会给）。

---

## 6.5 USB(VCP) 用途区分（master_process.c）

| 编译宏 | USB 用途 |
|---|---|
| `CHASSIS_BOARD` | 调试参数记录：VOFA 遥测 + 台架指令 |
| `GIMBAL_BOARD`（默认） | 与自瞄上位机通信：二进制 `VisionToGimbal`(29B, SP 帧头+CRC16) / `GimbalToVision`(43B, 含四元数+CRC16) 帧 |
| `GIMBAL_BOARD` + `GIMBAL_DEBUG_ENABLE=1` | 云台板调试参数记录：文本 `yaw,pitch[,fire]` / `GIM`/`VIS` 行 |

`GIMBAL_DEBUG_ENABLE` 定义在 `robot_def.h`，默认 0；调云台台架时打开它，USB 让给调试记录，不接自瞄。

## 7. 参考生成（两模式）

- **自瞄**：上位机 `VisionToGimbal {yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc}`（绝对值）→ 直接填 `GimbalReference_t`。
- **遥控**：摇杆给目标角 `{yaw, pitch}`，`vel=acc=0`（或给角速度指令）→ 同一结构。

两者之后走**完全相同的 IK + LQR + 力控**。

---

## 8. 系统辨识计划（TODO）

对 yaw / pitch 各做一次（底盘已有辨识经验可复用）：

1. **惯量 J**：恒力矩阶跃 → 测角加速度，`J = τ / θ̈`（或扫频拟合）。
2. **粘滞 B + 库伦 Fc**：多档速度匀速 → 力矩随速度斜率 = B，截距 = Fc。
3. 填入 `model/lqr_ident_table.c`，用脚本（建议放 `tools/gimbal_model/`）算 `lqr_gain.c`。

---

## 9. 迁移顺序

1. **建目录 + 头文件**（本框架，已完成骨架）。
2. **`output_map.c` + DM4310 MIT 力矩**：先让 yaw/pitch 能直接受恒力矩 → 验证力控通路。
3. **系统辨识**：标 J/B/Fc，生成 `lqr_ident_table` + `lqr_gain`。
4. **`gimbal_control.c`**：LQR+计算力矩内环，替换现有 PID（保留 `GIMBAL_FREE_MODE` 等调试路径做 A/B）。
5. **`reference.c` + IK**：接自瞄轨迹与遥控角度，替换 `robot_cmd` 里的 yaw/pitch 目标直给。
6. **`gimbal_guard.c`**：安全保护（失联超时、限位、超力矩）。
7. 旧 `gimbal.c` 的 `change_spd_ford()` 重力 bang-bang 前馈随之删除（被 `gravity_ff.c` 取代）。

---

## 10. TODO 清单（填好前禁止上电）

- [x] `gimbal_config.h`：DM4310 yaw/pitch CAN ID（yaw 0x001 / pitch 0x004）。
- [ ] `gimbal_config.h`：DM4310 主机ID(master ID) 接入方式（yaw 0x011 / pitch 0x008，dmmotor.c 暂不支持，需扩展）、转矩常数、J/B/Fc。
- [ ] `model/lqr_ident_table.c`：系统辨识结果。
- [ ] `model/lqr_gain.c`：LQR 增益（离线脚本生成）。
- [ ] `control/output_map.c`：DM4310 力矩方向/限幅核对。
- [ ] `control/gravity_ff.c`：云台质心位置、重力臂（CAD/实测）。
- [ ] IK 符号与 `ins_task` 坐标系核对（见 doc 第 10 节符号清单）。
