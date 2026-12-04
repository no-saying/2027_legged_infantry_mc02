# 串联腿平衡车 交接文档

> 更新于 2026-12-04。起始工作区曾回退到 **u_d 前馈修复验证通过的时刻**（2026-12-04 18:28）；
> 随后已恢复拉格朗日动力学模型，并将关节到虚拟腿的拟合范围扩展到 0.125 m。当前代码已编译，
> 新生成的固件尚未烧录；此前烧录固件仍是旧版 PDF 模型。拉格朗日模型参考代码仍保留在
> [tools/chassis_model/lagrangian_model_reference.md](../../tools/chassis_model/lagrangian_model_reference.md)。

---

## 1. 当前固件状态（务必先看）

| 项 | 状态 |
|---|---|
| 回退点 | u_d 实车验证 `[0.424, 0.424, 0.484, 0.484]` 与 `model_ud` 表插值一致那一刻 |
| 工作区模型 | 拉格朗日模型已恢复；A_orig 对称，腿长运动学五次拟合覆盖 0.125~0.330 m |
| MJCF 质量 | 原始总质量 16.4255 kg；按整车称重 16.1 kg 对质量/惯量缩放 0.9801804 |
| 摆角配平参考 | `CHASSIS_COM_FWD_BIAS=0.01 m`，临时值，与辨识/仿真同步 |
| 当前构建 | `build/Basic_Framework_MC02.hex`，FLASH 166392 B；尚未烧录 |
| 板上固件 | 仍是旧版 PDF 模型的先前固件，勿用于 LQR 平衡 |
| 已验证 | Python A_orig 对称性、开环不稳定极点、LQR 网格谱半径；`make -j8` 成功 |
| LQR 表 | 运行时当前读取解析模型 K/u_d；MJCF 辨识已改为六输入静态平衡及左右对称 K，且正在按固件 ±4 N·m 轮矩限幅筛选；尚无可用全范围表 |
| 未验证 | 新固件实车 LQR 平衡、完整起身、无架自恢复 |

当前工作区各控制文件的主要参数：

```
balance_control.c
  LQR_GAIN_SCALE_WHEEL = 1.0
  LQR_GAIN_SCALE_LEG   = 0.15
  LQR_SCHED_MIN        = 0.176      // 低于该腿长统一用 0.176m 那格 K/u_d
  u_d                  = LQRUd_Get()  // 当前来自解析模型表，尚未实车验证
  轮矩限幅 ±4 N·m ; 虚拟腿摆矩 ±12 N·m

leg_length_ctrl.c
  Kp=2000, Ki=120, Kd=30, IntegralLimit=40
  LEG_F_MAX=400 N, LEG_F_MIN=-100 N, LEG_HARD_MAX=0.320 m
  gravity_scale 默认 0（由 chassis_gravity_ff_scale 显式打开）

chassis.c
  CHASSIS_STANDUP_EXTEND = 0
  LEG_LMIN_PDF = 0.100（仅退出判据）  LEG_DRAW_MIN = 0.125（实际收腿目标）
  LEG_NOMINAL = 0.220, LEG_RAISE_RATE = 0.06 m/s
  CHASSIS_COM_FWD_BIAS = 0.01 (临时值，待整车质心测量确认)
  chassis_balance_arm 默认 0，USB B,1 使能
  起身退出六条件 + 8s 超时兜底；LQR 阶段站稳后才伸腿
  LQR 腿摆软限位 25°→30°

fault_detect.c
  |θ_l| > 35°            立即 FAULT_DEAD（任何模式）
  |θ_L − θ_R| > 60°      A1
  单腿摆角 55°/70°、摆角速度 540/720°/s  A1/A2
  l > 0.30 m 且摆角 > 30°  A1
```

⚠️ 工作区新固件可以编译，但当前 K/u_d 仍是解析模型表，辨识输出也未通过静态承重检查。
不要烧录用于平衡测试；接入并验证辨识表后，再从架上测试开始。

---

## 2. 项目/硬件速览

- MCU：STM32H723VG，FreeRTOS，`ChassisTask()` 1 kHz（检测层 200 Hz，DM 力矩环 500 Hz）。
- 串联腿五连杆：每腿 2 个达妙 **DM8009**（协议 t_max=54 N·m，v_max=45 rad/s），
  电机 ID1~ID4，左腿=ID1+ID3、右腿=ID2+ID4；正力矩方向与标定见
  `application/chassis/MOTOR_DIRECTION.md`。
- 轮子：DJI M3508（C620），ID2=左轮、ID1=右轮（同上文档）。
- LQR 状态 `X=[s, s_dot, phi, phi_dot, θ_ll, θ_ll_dot, θ_lr, θ_lr_dot, θ_b, θ_b_dot]`，
  输入 `U=[Twl, Twr, Tbl, Tbr]`。

### 编译 / 烧录

```bash
export PATH=/home/yeht/arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi/bin:$PATH
make -j8
# 烧录（JLinkExe）：
printf 'loadfile <abs>/build/Basic_Framework_MC02.hex\nr\ng\nexit\n' > /tmp/fl.jlink
JLinkExe -device STM32H723VG -if SWD -speed 4000 -autoconnect 1 -CommanderScript /tmp/fl.jlink
```

### 调试注意

- **J-Link 与 Ozone 互斥**：Ozone 打开并连接时 JLinkExe 会一直阻塞，烧录/读取都要先关 Ozone。
- **地址每次编译都会变**：不要硬编码 `chassis` 地址，用 gdb 现取：
  ```bash
  arm-none-eabi-gdb build/Basic_Framework_MC02.hex -batch \
    -ex 'p/x &chassis' -ex 'p/x &chassis.ctx.state.s' -ex 'p/x &chassis.ctx.mode' ...
  ```
- 复位后 `uwTick` 会冻结十几秒（初始化关中断 + BMI088 标定），IMU `valid=0` 约 20~25 s，
  这是正常的，不是故障。
- `chassis.fsm.overtime=1` 会把 FSM 锁在 DEAD，需要急停确认（写 0）后才能恢复。
- DM 电机靠 `last_feedback_ms` 判在线：反馈一停（>200ms）就不出力。命令力矩正常但
  关节不动时，先查反馈是否还新鲜，再怀疑机构。

---

## 3. 站起来（DrawBack）流程

`ChassisInit` 后 `mode=DEAD`，IMU 有效后自动 DEAD→RESURRECTION→MATURE。进入 MATURE 且
`chassis_balance_arm=1` 时启动起身：

1. **摆正**：保持髋高投影不变，把两条腿收到 `LEG_DRAW_MIN`，摆角回竖直；
2. **退出条件**（六项）：`|l−0.10|<0.05`、`|θ_l,i|<15°`、`|l_L−l_R|<0.04`、
   `|θ_b|<0.45 rad`、`|roll|<20°`，或 8s 超时兜底；
3. **抬升**：LQR 稳定（`|θ_b|<0.15`、`|θ_b_dot|<0.6`、`|θ_ll/lr|<0.15`、`|s_dot|<0.25`）
   后按 0.06 m/s 把腿长抬到 `LEG_NOMINAL=0.22`。

台架上车体被架子托住、轮子不承重时，接触检测会误判腾空：`standup_active` 和
`chassis_balance_arm` 期间强制 `need_flight=0`。

---

## 4. PDF 建模错误（工作区已修正，板上旧固件仍未修正）

### 4.1 现象

- 腿摆动力学"消失"：左右腿剪刀式乱摆；
- 轮子力矩长期打满（曾损坏减速箱）；
- 闭环 K 与解析模型对不上。

### 4.2 根因

PDF《串联腿机器人建模与控制》：

- 式(34) 声称 `A_orig` 的行序是 `[θ_wl, θ_wr, θ_ll, θ_lr, θ_b]`；
- 但式(40)–(53) 实际填的第 3/4/5 行是 **前进 s / 俯仰 θ_b / 偏航 φ**，腿摆方程整段缺失；
- `B_u` 也印证：第 3 行 = `1/Rw`（前进力）、第 5 行 = `±Rl/Rw`（偏航），不是腿行。

运行时用 `A_orig·Θ̈ = B_u·U + B_x·X_sub + B_offset`、`Ẍ_acc = T_acc·Θ̈`，于是：

```
θ_ll 状态 → 被当成前进方程
θ_lr 状态 → 被当成俯仰方程
θ_b  状态 → 被当成偏航方程
```

腿摆动力学完全缺失。这不是参数不准，是**结构错位**，调参数永远调不好。

### 4.3 正确推导（拉格朗日）

直接用动能 `T` 求质量矩阵 `A_orig = ∂²T/∂Θ̇²`，它必然对称；势能给出
`B_x`（重力刚度）和 `B_offset`（重力常数）。要点：

- `A_orig[4][4] = i_b + m_b·l_c²`（不是 PDF 的 `i_b + m_b·l_c²·sin²φc`）；
- 腿自惯量要含 `i_ll + m_ll·lw²`（绕轮心转动）；
- 对称填充下三角，`max|A−Aᵀ| = 0`。

完整代码（Python 生成器版 + C 运行时版）见：
`tools/chassis_model/lagrangian_model_reference.md`。

### 4.4 验证记录

- `max|A_orig − A_origᵀ| = 0`；
- 开环两对不稳定极点：约 `±24.29`（前进/俯仰）、`±16.71`（腿摆），符合倒立摆 + 腿摆；
- 闭环谱半径 `0.9989 < 1`；
- 腿矩行 K 左右镜像同步（共模弱阻尼 ~0.2，差模强抑制 ~8.7）。

### 4.5 修正模型后仍存在的偏差（重要）

拉格朗日模型解决的是**结构错误**，不等于参数准。mujoco 有限差分辨识发现：

| 项 | 解析模型 | mujoco 辨识 | 影响 |
|---|---|---|---|
| 轮→前进增益 `b_acc[0][0]` | 6.428 | 0.23（物理估算 0.83） | 差 28×，用解析 K 会变成正反馈 |
| 腿矩前馈 `u_d` | 1.88 N·m | 0.484 N·m | 差 4×，腿被持续往后推 ≈12.5° 摆角偏置 |

因此运行时 K/u_d 应使用辨识表。但当前代码实际由 `lqr_gain.c` 从
`model_generated.c` 读取解析模型表；辨识表还没有接入。辨识脚本现已修正为分别求左右腿力、摆矩
与轮矩，并检查两腿摆角、腿长及底盘状态残差；在 `0.176~0.228 m` 得到约 73~80 N 腿力、
闭环谱半径约 0.9997~0.9999。辨识权重本轮调整为俯仰 `Q=500`、腿矩 `R=10`、轮矩 `R=2`；
`0.253 m` 的静态解已达到固件 ±4 N·m 轮矩上限并未通过残差检查，更长腿长不可行，非线性平衡
仿真仍未通过。**运行时 K 仍未调好，当前新固件不能用于实车 LQR 平衡。**

代码与 MJCF 输入映射复核：物理左右腿、左右轮顺序及正摆矩方向相符；在静态支撑点做小信号
MuJoCo 检查，正 `TwL/TwR` 均产生正前进加速度，正 `ML/MR` 分别使对应腿正向后摆。辨识器曾
只扰动大腿关节速度来代表虚拟摆角速度，未满足五连杆闭链速度约束；现已改为沿闭链位形有限差分
求一致的关节速度向量。MJCF 闭环静态点仍有约 `-4 m/s²` 前进残差，现被 `0.5 m/s²` 检查拒绝。
`sim_balance.py` 已对齐固件轮矩 ±4 N·m、腿长 PID 参数和 `0.01/l` 重心偏置；其默认重力前馈
仍按固件默认关闭。临时用 `0.176/0.202/0.228 m` 三点辨识 K/u_d 与平衡腿力回放时，三点均在
`0.33~0.35 s` 因腿长越界倒下；完整表生成在 `0.176 m` 因前进加速度残差 `-4.164 m/s²`
被拒绝。脚本自带的旧 K 对比只测解析 K，不代表辨识 K 的非线性验证。

MJCF 全身质心复核发现：模型在 `θ_l=0` 时总质心仅比轮轴前约 2~3 mm；应用旧的
`θ_ref=-0.02/l` 后，纯 MJCF 总质心落到轮轴后约 23~25 mm，说明原始 MJCF 未体现代码假定的
前向实车质心偏置。临时把 base_link 质心前移约 24.4 mm 后，`0.228 m` 点前进残差从约
`-4.0` 改善到 `-3.2 m/s²`，仍未达到静态平衡阈值。现将显式补偿暂降为 10 mm 继续对照；
最终值要由实车质心测量/平衡辨识确认，不能只靠调 Q/R 把静态误差吸收进 K。
10 mm 对照仍未通过：全范围辨识在 `l=0.176 m` 的前进加速度残差约 `-4.086 m/s²`；
`l=0.228 m` 的临时解触及轮矩 ±4 N·m 限幅。固件已编译但未烧录，K 表仍不可用。

其余腿长格点已全部计算诊断 K，完整矩阵见
`tools/chassis_model/lqr_gain_diagnostic.json`。K 用 SciPy DARE 计算，闭环谱半径约
`0.999997~0.999999`；但九个工作点静态残差均超限，矩阵当前仅用于诊断、不能上车：

| l (m) | max equilibrium residual | closed-loop radius | max \|K\| |
|---:|---:|---:|---:|
| 0.125 / 0.151 / 0.176 | 4.086 | 0.999997 | 46.90 |
| 0.202 | 4.073 | 0.999998 | 35.00 |
| 0.228 | 4.995 | 0.999999 | 24.97 |
| 0.253 | 14.568 | 0.999999 | 12.26 |
| 0.279 | 24.655 | 0.999999 | 5.78 |
| 0.304 | 34.073 | 0.999998 | 11.69 |
| 0.330 | 43.270 | 0.999999 | 20.41 |

---

## 5. 台架测试接口与踩过的坑

命令结构体都是 `{magic, seq, timeout_ms, ...}`，写 Ozone/JLink 触发，`seq` 变化即重新触发：

| 接口 | magic | 作用 |
|---|---|---|
| `chassis_bench` | — | 单电机力矩（J/W） |
| `chassis_legtest` | 0xB3E5C002 | 腿长闭环 |
| `chassis_wheelspeed` | 0xB3E5C003 | 轮速环 |
| `chassis_lqrtest` | 0xB3E5C004 | 只算 LQR、不下发力矩 |
| `chassis_hiptest` | 0xB3E5C005 | 摆角闭环（锁存触发时腿长） |

### 坑 1：hiptest 大摆角下"关节不动"

腿长 `l` 是**轮心→髋关节**的距离，髋关节离地高度是：

```
H = l·cosθ + r_轮
```

摆角环锁存 `l` 不变、直接往中位摆时，`H` 会随 `|θ|` 减小而升高，等于把车体往上顶，
腿就顶死在 +33°/−42° 之类的角度。注意 hiptest 的虚拟摆矩被钳在 **±6 N·m**，
映射到 DM8009 的电机力矩只有约 1~5 N·m（电机本身 t_max=54 N·m，并没有到限），
所以"腿不动"要区分是权限不够还是被结构顶住。

正确做法：摆正过程中保持 `H` 不变，腿长按

```
l_ref = (H − r_轮) / cosθ        // r_轮 = MODEL_R_WHEEL
```

自动收短；必要时再留 10~15 mm 余量。收腿后实测能从 +52°/−53° 摆回 +33°/−42°。

### 坑 2：30°/35° 判据只该给 LQR

`fault_detect.c` 的摆角阈值（35° 立即失能、55°/70°、`l>0.30 && θ>30°`）是为平衡态
设计的保护。台架 hiptest 从大摆角回位时会被判 `FAULT_DEAD`，模式在 DEAD↔MATURE
之间振荡，测试根本跑不起来。若再做回位，需要给"测试激活"加旁路（按 `magic` 判断，
且只在 `chassis_test_active` 时跳过摆角类判据）。

### 坑 3：剪刀腿

单电机台架测试（chassis_bench）很容易把一条腿单独推到极限，造成左右剪刀交叉。
恢复必须用控制（hiptest + 上面的投影高度约束），不要硬掰。若两条腿互相顶住，
先收腿再摆，并考虑一次只回一条腿。

### 坑 4：虚拟摆矩钳位

hiptest 里 `m_theta` 被钳在 ±6 N·m（虚拟髋矩），经雅可比映射到 DM8009 一般是
1~5 N·m，远低于电机 54 N·m 的 t_max。要让腿在大负载下动弹，先确认是权限不够
（可以放宽 ±6），还是结构顶住（此时再加大力矩只会烧电机/损坏减速箱）。
`OutputMap_Apply()` 还有关节力矩 ±40 N·m 的钳位。

---

## 6. 未完成 / 建议下一步

1. 修正 `identify_lqr_table.py` 的平衡解与辨识表输出，确认腿推力能支撑机体，再将 K/u_d 独立接入运行时；
2. 先用 `lqrtest` 确认前馈与历史实测值 `[0.424, 0.424, 0.484, 0.484]` 一致；
3. 实车 LQR 平衡（架子 → 无架），注意轮矩 ±4、腿摆 ±12 的限幅；
4. 无架状态下最短腿长自恢复（PDF 11 DrawBack，`lmin=0.10` 只是判据，实际收腿
   目标 0.125 是模型有效下限）；
5. 左右腿不对称问题（曾有单电机测试造成的大角度残留）需要用对称激励重新辨识。

## 7. 相关记录

- `application/chassis/MOTOR_DIRECTION.md`：电机方向映射（轮 ID2=左、ID1=右）
- `application/chassis/BENCH_CHECKLIST.md`：台架检查清单
- 记忆文件（`~/.claude/projects/.../memory/`）：
  - `leg-length-loop-tuning.md`：腿长环参数与三个 bug（力映射/频率/重力前馈）
  - `motor-direction-map.md`：电机方向
  - `lqr-model-aorig-fix.md`：A_orig 根因与拉格朗日修正
