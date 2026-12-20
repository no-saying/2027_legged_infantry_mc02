# 速度状态增益：完整 DARE 重算实验

本实验按提醒执行：没有运行时缩放 K 的任何列。R_wheel 每改一次，就用同一组 1 ms 离散 A/B 重新求整张 DARE 表，再编译到独立 host 表，并通过当前 C 平衡器/交接器仿真。**活动固件增益表没有改动，也没有生成或烧录固件 HEX。**

## 结论

在这组模型上，单独把对角 `Q[s_dot]` 从 40 降到 0，186.5 mm 节点的 raw DARE 轮速列只从约 −10.10/−10.71 变到 −9.93/−10.50，约 1.7%–1.9%。把 `R_wheel` 从 4 提到 128，左轮速度增益也只到约 −9.53；提到 256 才降到 −8.87，但腿矩 pitch 增益同时扩大至约 −99.5/−103.7，host 12 s 三个场景均未收稳。**继续单纯提高 R_wheel 不是可接受的减益路径。**

`R_wheel=4` 的完整 raw DARE 表在当前 host 的 20 s 双轮触地 +/−20 N 推扰中都收稳；相同工况下活动 HEAD 表出现持续往复、末段速度约 ±0.284 m/s。这个对照是有用的诊断结果，但不能归结为“只降低了速度增益”：整张 K 都不同，包括 wheel pitch 和 hip pitch 项。

| 表 | 186.5 mm 左/右轮 `K_speed` | 左/右轮 `K_pitch` | 左/右髋矩 `K_pitch` | 当前 host 推扰结果 |
|---|---:|---:|---:|---|
| 活动 HEAD | −19.36 / −19.36 | +10.98 / +10.98 | +26.45 / +26.45 | ±20 N 后 20 s 未收稳，末段速度峰值约 0.284 m/s |
| 完整 DARE，R_wheel=4 | −10.10 / −10.71 | +54.50 / +26.37 | **−25.39 / −5.53** | ±20 N 后 20 s 均收稳，末段速度峰值 0.0174 / 0.0013 m/s |
| 完整 DARE，R_wheel=256 | −8.87 / −9.11 | +27.99 / +27.72 | **−99.45 / −103.74** | 12 s 无推/±20 N 均未收稳 |

R_wheel=4 raw DARE 表把轮 pitch 增益放大并翻转了左髋矩 pitch 增益符号；它是完整 DARE 解，不是单列缩放，但变化显著，仍不能建议直接上实车。

## 极点和模型可信度

候选的节点极点和将 A/B、K 按腿长线性插值后得到的 phase2 半径都在单位圆内：R_wheel=4 的 phase2 插值最大模约 0.999779，R_wheel=256 约 0.999957。HEAD 表用**同一份新生成 A/B**检查得到 phase2 插值最大模约 1.00103。

这些数字不能作为稳定性认证，因为这次模型 50 ms 静态配平检查是 **0/21 有效节点**；配平轮矩触及 ±3 N·m，50 ms 轮缘速度最大约 2.53 m/s。线性化点在漂移，极点只作诊断。模型候选也不是已验证的实车辨识来源。

Host 仿真使用当前 C `balance_control.c`、C `standup_handover.c`，并从当前 `chassis.c` 编译选定的参考/软限幅任务块；腿长/轴向力环与 stand-up 其余环仍是 Python，模型为理想状态的平面 MuJoCo，无电机/CAN 延迟。当前任务条件已包含位置参考在缓交完成后锁存、速度误差在停稳 1 s 前限 ±0.12、摆角 40° 回中门槛。完整局限、原始轨迹、逐节点 K 和源哈希见 [机器结果](results.json)。

## 候选文件

- [R_wheel=4 DARE 表](table_Rwheel4/lqr_ident_table.c)（只在独立 host 表目录）
- [R_wheel=256 DARE 表](table_Rwheel256/lqr_ident_table.c)（只在独立 host 表目录）
- [权重敏感度结果](weight_sensitivity.json)
- [完整识别输入 A/B](identified_model_1ms.npz) 与 [识别说明](identified_model_1ms.json)
- [候选构建和短仿真脚本](build_and_run.py)、[20 s 推扰脚本](run_long_push_cases.py)、[极点/轨迹审计脚本](audit_results.py)

## 如何复跑

```bash
PYTHONPATH=tools/chassis_model python3 tools/chassis_model/identify_lqr_table.py \
  --position-weight 50 --speed-weight 40 --wheel-r-weight 4 \
  --output-json tools/chassis_model/lqr_speed_weight_sweep/speed_gain_reduction/identified_model_1ms.json \
  --output-npz tools/chassis_model/lqr_speed_weight_sweep/speed_gain_reduction/identified_model_1ms.npz
PYTHONPATH=tools/chassis_model:tools/chassis_model/lqr_speed_weight_sweep/speed_gain_reduction \
  python3 tools/chassis_model/lqr_speed_weight_sweep/speed_gain_reduction/build_and_run.py
PYTHONPATH=tools/chassis_model:tools/chassis_model/lqr_speed_weight_sweep/speed_gain_reduction \
  python3 tools/chassis_model/lqr_speed_weight_sweep/speed_gain_reduction/run_long_push_cases.py
PYTHONPATH=tools/chassis_model:tools/chassis_model/lqr_speed_weight_sweep/speed_gain_reduction \
  python3 tools/chassis_model/lqr_speed_weight_sweep/speed_gain_reduction/audit_results.py
```

下一步要把这条路径变成可烧录方案，必须先得到实车/有效平衡点附近可信的 A/B 或闭环辨识，并用该来源重新求整表。此目录内的 host 表不应拷入活动固件目录。
