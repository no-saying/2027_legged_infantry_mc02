# 地面恢复 / LQR 交接测试日志（2026-12-15 ~ 2026-12-16）

测试方式：USB 遥测 + `tools/recovery_monitor.py --arm --keep-armed --csv ...`。
LQR 每帧间隔约 12 ms，表中饱和比例按有效遥测帧统计。“DEAD 后腿长/摆角”在电机离线后会变成估计器假值，不代表真实机械姿态。

CSV 归档：本目录 `csv/`。

---

## 0. 当前结论摘要

- 目标 170 mm：停在 DrawBack，pitch 30.6°，只差 pitch 门限。
- 目标 150 mm（保持模式）：pitch 31.1°，只差 pitch 门限。
- 目标 120 mm（保持模式）：pitch 24.3°，所有交接位满足（`0x7ff`），轮子目视接地。
- 目标 120 mm 接 LQR：多次都失败——轮矩饱和、腿矩饱和、单腿摆角发散到 ~40°。
- 目标 100 mm：交接 pitch 降到 17.0°，LQR 仍在约 0.25 s 内失败；随后 Recovery phase6 扫腿把机器人翻成仰面并硬停。
- 定位到的关键问题：
  1. 初始剧烈振荡主要来自悬空阶段腿长位置环刚度过高（Kp=800）+ `extend_assist` 在参考附近 0/22 N 开关。
  2. LQR 交接失败的一个主要输入问题是 `rec_return` 把恢复段估计的 `moment_theta`（含地面反力项）作为 startup 腿矩带入 Mature，交接后立即把两腿腿矩打到 −12 N·m，腿被压塌。
  3. 调整短腿 LQR 腿摆/轮矩权重只能改变增益大小，不能解决启动腿矩注入和执行器饱和问题。
- 最后两项修改已写入代码并通过 80 项模型测试，但最后一次编译后 J-Link 不在线，**尚未烧录、尚未实测**：
  - 悬空阶段腿长 PID 有效刚度降到 25%，`extend_assist` 按 `gravity_scale` 门控；
  - 地面 DrawBack 交接的 startup 腿矩改为 0（从 0 平滑升到 LQR 输出），不再继承恢复段 `moment_theta`。

---

## 1. 固件修改时间线

### 1.1 初始状态（旧版 120 mm 交接）
- `RECOVERY_HANDOVER_LENGTH_M = 0.120 m`
- 摆腿：限速 150°/s，Kp=80，Kd=4，摆矩限幅 30 N·m
- DrawBack 横滚差动限幅 12 mm，最终摆角目标 0°
- 交接门限：`REC_DRAW_PITCH = 0.50 rad (28.6°)`，pitch 角速度门限 1.0 rad/s，稳定 50 ms
- LQR 表来源：`doc/validation/lqr_weight_retune_20261215/lqr_scheduled.json`

### 1.2 目标 170 mm（测试 2）
- `RECOVERY_HANDOVER_LENGTH_M 0.120 → 0.170 m`
- 其余参数未变。

### 1.3 目标 150 mm + 初版降噪
- `RECOVERY_HANDOVER_LENGTH_M 0.170 → 0.150 m`
- DrawBack 横滚差动限幅 `12 → 3 mm`
- 摆腿 Kp `80 → 120`、Kd `4 → 5`、最终摆角目标 `-2°`
- 关闭 LQR 交接：`RECOVERY_HOLD_AT_STAND=1`（仅测试保持姿态）

### 1.4 摆腿降冲击（用于 150/120 mm 保持测试）
- 摆腿限速 `150 → 60 °/s`
- Kp `120 → 80`，Kd `5 → 4`，摆矩限幅 `30 → 24 N·m`
- 目标改回 120 mm（保持模式）

### 1.5 120 mm 接 LQR（未加稳态门限）
- `RECOVERY_HOLD_AT_STAND=0`
- 其余同 1.4。

### 1.6 增加稳态交接准入
- `REC_DRAW_PITCH_RATE 1.0 → 0.15 rad/s`
- 交接前要求：
  - 两腿长度速度 `< 0.05 m/s`
  - 两腿摆角速度 `< 0.20 rad/s`
  - pitch 角速度 `< 0.15 rad/s`
  - 连续满足 `150 ms`

### 1.7 短腿 LQR 摆腿权重重调（第一次）
- 设计文件：`doc/validation/lqr_swing_retune_20261216/lqr_scheduled.json`
- 仅修改短腿调度（`<0.15 m`）：
  - `short_leg_weights.swing_rate_q：40 → 800`
  - `short_leg_weights.hip_r：0.4 → 2.0`
- 0.125 m 腿长：腿矩行自摆角增益 `49.9/55.3 → 18.4/19.4`，摆速增益 `6.1/5.5 → 7.7/7.1`
- 同步更新 `test_balance_integral.py` 的设计路径并写入新表。

### 1.8 目标 100 mm + 初始振荡处理（第一条）
- `RECOVERY_HANDOVER_LENGTH_M 0.120 → 0.100 m`
- `LEG_EXT_RATE_KD 2000 → 120 N/(m/s)`，连续刹车限幅 `80 N`
- 超速硬切改用滤波后的 `len_rate_f`（不再用原始 noisy `length_dot`）
- DrawBack 增加 **0.30 s 平滑软启动**：`LegLengthCtrl.output_scale` 和摆腿力矩从 0 按 smoothstep 升到 1

### 1.9 LQR 腿摆权重微调 + 轮矩权重 / 限幅尝试
- 短腿 `hip_r 2.0 → 1.5`：0.125 m 自摆角增益 `18.4/19.4 → 20.3/21.4`
- 曾临时把轮矩上限 `3.0 → 2.5 N·m`，随后按要求恢复 **3.0 N·m**
- 改为加重短腿轮矩权重：`short_leg_weights.wheel_r 12 → 16`
  - 0.125 m 轮矩行 pitch 系数 `K[0,8]：23.36 → 21.66`
  - 轮矩行速度系数 `K[0,1]：12.33 → 11.28`
- 同步更新 `sim_balance.py` 中的轮矩限幅和测试期望，测试 80 passed。

### 1.10 最后测试后新增（已编译，尚未烧录/实测）
- 悬空腿长环：`gravity_scale=0` 时位置 PID 有效刚度降为 **25%**，承重后平滑恢复到 100%
- `extend_assist` 乘 `gravity_scale`，悬空时不再 0/22 N 开关
- `rec_return`（`CHASSIS_RECOVERY_FALL_SEQ=1`）交接 startup 腿矩设为 **0**：
  - 不再传 `est->joints.leg[].moment_theta`（恢复段估计值含地面反力项）
  - 由 `StandupHandover_Blend` 从 0 平滑升到 LQR 输出
  - 旧台架路径（`FALL_SEQ=0`）保留原逻辑

---

## 2. 逐次测试记录

### 测试 1：旧版 120 mm 直接交接 LQR
- 时间：2026-12-16 00:37
- 固件：1.1 旧参数，目标 120 mm
- CSV：`csv/real_handover_test2.csv`
- 结果：
  - DrawBack 过程中进入 Mature：`t=1.13 s`，pitch raw `+20.97°`，腿长 `117.4 / 109.7 mm`，摆角 `9.19 / 7.66°`
  - LQR 仅维持 `0.444 s`（38 帧）：
    - 轮矩饱和 47%，两轮同时饱和 37%
    - 腿矩饱和 87%
    - pitch 范围 `-23.6° ~ +21.1°`
    - 最大摆角 `39.7°`
  - `t=1.58 s` 退回 Recovery phase6，`t=1.80 s` 进入 DEAD；之后有重新上电/恢复尝试，最终 `t=6.14 s` DEAD。
  - 现象：轮子空转、右腿摆角发散，LQR 拉不住。

### 测试 2：目标 170 mm 交接门限测试
- 时间：2026-12-16 00:51
- 固件：1.2，目标 170 mm，HOLD=0
- CSV：`csv/real_handover_test3.csv`
- 结果：
  - 全程停在 `RECOVERY / phase=11`，没有进入 Mature，也没有故障。
  - 稳态：pitch raw `+30.6°`，腿长 `169.4 / 153.3 mm`，摆角 `7.8 / 5.2°`，roll `-1.17°`
  - `exit_bits = 0x7df`：仅缺 bit5（`|pitch| < 28.6°`）
  - 说明：目标 170 mm 导致静止姿态 pitch 太大，机器人停在交接门前。

### 测试 3：目标 150 mm 保持模式（不接 LQR）
- 时间：2026-12-16 01:32
- 固件：1.3 + 1.4，`RECOVERY_HOLD_AT_STAND=1`
- CSV：`csv/hold150_test2.csv`
- 结果：
  - 全程 `RECOVERY / phase=11`，无故障，用户确认 8 s 后自动 `B,0` 失能。
  - 稳态：pitch raw `+31.1°`，腿长 `151.5 / 145.7 mm`（差 5.8 mm），摆角 `2.52 / 1.37°`
  - `exit_bits = 0x7df`（缺 bit5）
  - 稳态很平（pitch 标准差约 0.03°），但 pitch 没降下来；按映射估算轮子仍有 ~17/19 mm 离地间隙。
  - 用户反馈：最开始会响，后面好了；传动此前松动已重新紧固。

### 测试 4：目标 120 mm 保持模式（不接 LQR）
- 时间：2026-12-16 01:48
- 固件：1.4，目标 120 mm，`RECOVERY_HOLD_AT_STAND=1`
- CSV：`csv/hold120_test.csv`
- 结果：
  - 全程 `RECOVERY / phase=11`，无故障，稳定停住。
  - 稳态：pitch raw `+24.3°`，腿长 `126.0 / 120.3 mm`，摆角 `6.07 / 4.14°`，`exit_bits = 0x7ff`
  - 稳态很平（pitch std ≈0.045°，摆角波动 0.002°）。
  - 用户目视确认：**该保持姿态轮子接触地面**。
  - 但日志显示初始摆动阶段严重振荡：
    - 腿长在约 285~346 mm 间以 ~15 Hz 交替，`lenL/R_dot` 达 ±2000 mm/s
    - 腿长力命令 `F` 在 ±330 N 跳变，`tau2/tau3` 交替打到 ±30 N·m
    - `osc_period_L/R` 记录到 27~38 ms（26~37 Hz）周期
    - 稳态后该振荡消失。
  - 后续定位：该阶段气弹簧/腿长 PID 与速度刹车、extend_assist 形成极限环；详见 1.8~1.10。

### 测试 5：目标 120 mm 接 LQR（未加稳态门限）
- 时间：2026-12-16 01:52
- 固件：1.5
- CSV：`csv/real_handover_120_lqr.csv`
- 结果：
  - `t=1.73 s` 进入 Mature：pitch raw `+20.52°`，腿长 `117.0 / 112.3 mm`，摆角 `9.43 / 8.07°`
  - LQR 维持 `0.420 s`（36 帧）：轮矩饱和 28%，两轮同时 14%，腿矩饱和 83%，pitch 范围 `-25.2° ~ +21.1°`，最大摆角 `39.6°`
  - `t=2.16 s` 回 Recovery phase6，`t=2.38 s` DEAD。
  - 现象：右腿摆角发散，车轮空转，机器人劈叉/坐地；DEAD 后电机离线导致遥测出现 740 mm 等假值。

### 测试 6：目标 120 mm + 稳态交接门限
- 时间：2026-12-16 02:07
- 固件：1.6
- CSV：`csv/real_handover_120_settled.csv`
- 结果：
  - `t=2.38 s` 在稳定姿态交接：pitch raw `+24.46°`，腿长 `126.6 / 120.1 mm`，摆角 `6.76 / 4.4°`
  - LQR 维持 `1.452 s`（122 帧）：
    - 轮矩饱和 66%，两轮同时 52%
    - 腿矩饱和 59%
    - pitch 范围 `-33.6° ~ +24.5°`
    - 最大摆角 `36.6°`
  - `t=3.84 s` 退回 Recovery phase5，3.85 s phase6，3.90 s 硬停 DEAD（`stop=2`）
  - 现象：LQR 失败后 Recovery 执行 TURN_OVER 翻身扫腿，摆角被带到约 45°/58°、腿被拉长，然后硬停；用户描述“摆腿摆过头、车坐地又重新进 recovery”。

### 测试 7：目标 120 mm + 短腿 LQR 摆腿权重重调
- 时间：2026-12-16 02:16
- 固件：1.6 + 1.7
- CSV：`csv/real_handover_120_swing.csv`
- 结果：
  - `t=2.42 s` 交接：pitch raw `+24.7°`，腿长 `129.3 / 122.2 mm`，摆角 `6.66 / 3.94°`
  - LQR 维持 `0.420 s`（36 帧）：
    - 轮矩饱和 83%，两轮同时饱和 **75%**
    - 腿矩饱和 61%
    - pitch 范围 `-6.0° ~ +24.7°`，最大摆角 `39.9°`
  - 尾部：Recovery phase6 再次扫腿，摆角到约 45°/60°，`t=3.2 s` DEAD；后续有重新上电/恢复记录。
  - 结论：降低短腿摆角刚度/提高阻尼和阻尼后仍失败；右腿腿矩打满 −12 N·m 仍无法阻止摆角发散，说明不是单纯权重问题。

### 测试 8：目标 100 mm + LQR 权重微调 + 初始振荡第一版修复
- 时间：2026-12-16 02:33
- 固件：1.6 + 1.7 + 1.8 + 1.9（含 3.0 N·m 轮矩上限、短腿 `hip_r=1.5`、`wheel_r=16`）
- CSV：`csv/real_handover_100_test.csv`
- 结果：
  - 初始振荡仍在：
    - 约 0.3~1.0 s 腿长 ±30 mm、力 ±50 N、关节力矩 ±24~30 N·m 抖
    - 用户反馈“开始的剧烈振荡还在，没消除掉”
  - `t=2.24 s` 交接成功：pitch raw `+16.99°`，腿长 `101.2 / 98.0 mm`，摆角 `5.11 / 4.22°`，`exit_bits=0x7ff`
  - LQR 仅维持 `0.252 s`（22 帧）：
    - 轮矩饱和 45%，两轮同时 36%
    - 腿矩饱和 **86%**
    - pitch 范围 `-1.8° ~ +17.0°`
    - 最大摆角 `34.4°`
  - `t=2.51 s` 退回 Recovery phase5，2.52 s phase6；随后扫腿把机器人翻成仰面，最终 IMU pitch≈182°、roll≈−179°，`t=3.32 s` DEAD，`fsm_estop=1 hard_stop=1 stop=2` 进入 DEAD。
  - 关键发现：进 Mature 后 24 ms 内两腿腿矩就打到 −12 / −11 N·m，腿长由 101/98 被压到 93/94 mm；与 `rec_return` 注入 startup `moment_theta` 有关。

---

## 3. 测试后尚未烧录的改动（1.10）

最后一次测试之后又改了以下内容，**已通过 80 项模型测试并编译，但因 J-Link 不在线尚未烧录**：

1. `leg_length_ctrl.c`
   - 悬空/未承重（`gravity_scale=0`）时位置环 PID 输出乘 25% 刚度
   - `extend_assist` 乘 `gravity_scale`，悬空时关闭
2. `fsm_recovery.c` `rec_return`
   - 地面恢复 `CHASSIS_RECOVERY_FALL_SEQ=1` 时 startup 腿矩 `[2],[3]=0`
   - 由 `StandupHandover_Blend` 在 50 ms 内从 0 平滑升到 LQR 输出
   - 不再把恢复段估计的 `moment_theta`（含地面反力项）带进 LQR

---

## 4. 待办 / 下一步验证

1. 插 J-Link、重新上电、烧录最新构建，重测 100 mm：
   - 先确认初始 0.3 s 的腿长/摆角剧烈振荡是否消失
   - 再确认交接后 24 ms 内腿矩是否还会顶到 −12、腿长是否还会塌到 93 mm
2. 若腿长振荡仍在：继续检查腿长 PID `Kp`/`Ki` 与输出映射/气弹簧补偿在悬空阶段的相互作用（目前仅验证了刚度缩放和 assist 门控的代码逻辑，未上机验证）。
3. 若 LQR 仍接不住：
   - 不再继续盲调摆腿权重；
   - 增加 LQR 捕获包络监督，超限中止回 Recovery；
   - Recovery 重入若腿已在 100~180 mm 工作区，跳过 phase6 TURN_OVER 扫腿，直接进 DrawBack/HOLD；
   - 实现能量整形兜底把状态拉回捕获包络后再交接。
4. 注意：100 mm 接近此前记录的 115 mm 机械卡死线；真实腿长在测试中已出现 94~98 mm，需要关注是否压卡/触底。

---

## 5. 测试 9：目标 120 mm，最新修复固件（2026-12-16 02:50）

- 固件：目标切回 **120 mm**；包含 1.10 两项修复（悬空腿长环刚度 25% + `extend_assist` 门控，地面交接 startup 腿矩清零）；LQR 短腿 `hip_r=1.5`、`swing_rate_q=800`、`wheel_r=16`，轮矩上限 3 N·m
- CSV：`csv/real_handover_120_latest.csv`
- 曲线：`plots/real_handover_120_latest.png`（pitch、左右摆角、机身速度 s_dot、轮矩、腿摆矩，已标注“接管后”区间）
- 结果：
  - 初始振荡明显改善：收摆前段腿长稳定在 ~310~312 mm，不再出现 ±30 mm 腿长抖动；摆角从 84° 平滑下降到 ~63°。
  - 交接 startup 腿矩已从 0 平滑上升，不再第一拍直接顶到 −12 N·m。
  - `t=2.09 s` 进入 Mature：pitch raw **+26.4°**，腿长 **133.0 / 125.5 mm**，摆角 **5.1 / 2.5°**，`exit_bits=0x7ff`。
  - LQR 阶段约 **0.74 s**：
    - 轮矩几乎全程饱和 **±3 N·m**
    - 腿摆矩多次顶到 −12 N·m
    - pitch 从 +26.4° 下滑到 −8.3°
    - 左摆角 5.1°→15.8°，右摆角 2.5°→32.1°
  - `t=2.83 s` 遥测变为 `mode=DEAD / power_state=0 / leg_online_mask=12→0`，但 `fsm_estop=0 / hard_stop=0`（无固件硬停，遥测随后冻结；未再出现 Recovery phase6 扫腿/翻仰面）。
  - 结论：初始振荡和 startup 腿矩注入已改善；但 120 mm 在 pitch 26.4° 时 LQR 仍饱和失败，需要继续做捕获包络/输出链路检查或调整交接姿态。


---

## 7. 测试 10：目标 120 mm + support_trim 解耦修复 + 力矩遥测（2026-12-16 03:20，成功）

- 固件：目标 120 mm；`output_map.c` 按 `support_trim` 配平轴向力计算解耦补偿；Mature breakaway 门限 115 mm；初始振荡修复；新增 `m_len/m_des/m_lim/tau_front/tau_rear` 遥测
- CSV：`csv/real_handover_120_decouple.csv`
- 结果：
  - `pitch raw +25.0°`、腿长 `130.1 / 124.2 mm`、摆角 `4.8 / 2.8°` 进入 Mature，`exit_bits=0x7ff`
  - 保持 MATURE **12 s**，无 fault/estop/hard_stop，未回 Recovery/DEAD
  - 最终：pitch raw `+3.5°`，腿长 `108.5 / 105.0 mm`，摆角 `-3.2 / -5.6°`，速度接近 0
  - `m_len` 稳态 `+6.5 / +6.6 N·m`，`m_des = m_len + u` 在 ±5 N·m 内，`m_lim ≈ m_des`
  - 腿矩饱和仅 `13 / 869` 帧（约 1.5%）；右摆角不发散
  - 初始 DrawBack 腿长标准差约 4 mm，`osc_period=0`，初始振荡消除
- 遗留：Mature 稳态存在约 **10.8 Hz** 的 pitch/轮矩极限环（pitch_dot、s_dot、u0/u1、轮速同频；pitch 约 ±1°、轮矩反复 ±3 N·m 饱和）；待调短腿轮矩权重/阻尼。

---

## 6. 相关文件

- CSV 归档：`doc/validation/handover_20261216/csv/`（含本次 `real_handover_120_latest.csv`）
- 曲线归档：`doc/validation/handover_20261216/plots/real_handover_120_latest.png`
- 原始日志：`/tmp/real_handover_*.log`、`/tmp/hold*.log`
- LQR 设计：`doc/validation/lqr_swing_retune_20261216/lqr_scheduled.json`
- LQR 固件表：`application/chassis/model/lqr_ident_table.c/.h`
- 主要固件文件：
  - `application/chassis/balance_task/standup_handover.h/.c`
  - `application/chassis/state_machine/fsm_recovery.c/.h`
  - `application/chassis/state_machine/fsm_mature.c`
  - `application/chassis/balance_task/leg_length_ctrl.c/.h`
  - `application/chassis/balance_task/balance_control.c`
  - `application/chassis/chassis_def.h`
- 测试：`tools/chassis_model/test_*.py`（当前 80 passed）
