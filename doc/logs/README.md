# 台架录波 CSV（2026-12-08）

来源：`/tmp/dbg_log*.bin`（J-Link 从 AXI SRAM2 `0x24020000` 导出的 192000 B 原始缓冲）。
导出脚本/说明见本文件末尾。

## 重要说明（先看）

1. **.bin 里不含 `dbg_log_n`**。`dbg_log_n` 决定环形缓冲的写索引（最新样本位置）。
   - 已知 `n` 的日志：CSV 已按 `w = n % N` 旋转成**时间顺序**；
   - 未知 `n` 的日志：CSV 是**缓冲区原始顺序**（列 `time_s` 只是序号×1 ms，不代表从起跑开始）。
2. 缓冲是**通道优先**（`dbg_log[ch][k]`）：每个通道 N 个样本连续存放。
3. 18:40–21:44 之间的多轮实车日志（包括 2.7/3.3 m/s 前冲那几次）都导出到同一个
   `/tmp/dbg_log10.bin` 被覆盖了，**只剩下面 6 个文件**。
4. 不同日志的固件通道布局不同（24 / 26 / 21 通道），见每行说明。

## 文件列表

| CSV | 时间 | 布局 | n / 环形 | 内容 |
|---|---|---|---|---|
| `dbg_log5.csv` | 18:02 | 24ch × 2000 | 未知（原始顺序） | s_dot ≤1.0，flags 6..30（交接完成类） |
| `dbg_log6.csv` | 18:12 | 24ch × 2000 | 未知（原始顺序） | 同上 |
| `dbg_log7.csv` | 18:14 | 26ch × 1840 | 未知（原始顺序） | s_dot ≤0.97，flags 6..31 |
| `dbg_log8.csv` | 18:19 | 26ch × 1840 | n=2022，w=182 | s_dot ≤0.99，flags 6..30（右腿摆角冲大那次） |
| `dbg_log9.csv` | 18:40 | 26ch × 1840 | n=1602（无绕回） | s_dot ≤0.73，flags 16..22（未交接，起身振荡那次） |
| `dbg_log10.csv` | 21:44 | 21ch × 2285 | n=3155，w=870 | s_dot ≤2.70，pitch_ref=−0.01（俯仰偏置前冲那次） |

## 通道表

### 24ch（log5/6）

```
0 theta_b, 1 theta_b_dot, 2 theta_L, 3 theta_R, 4 len_L, 5 len_R,
6 F_L, 7 F_R, 8..11 tau_id1..4, 12 s_dot, 13 Tw_L, 14 Tw_R, 15 s, 16 ref,
17 i_sd, 18 i_thb, 19 flags, 20 theta_L_dot, 21 theta_R_dot,
22 len_L_dot, 23 len_R_dot
```

### 26ch（log7/8/9）

```
0 theta_b, 1 theta_b_dot, 2 theta_L, 3 theta_R, 4 len_L, 5 len_R,
6 F_L, 7 F_R, 8..11 tau_id1..4, 12 s_dot, 13 Tw_L, 14 Tw_R, 15 s, 16 ref,
17 i_sd, 18 i_thb, 19 flags, 20 theta_L_dot, 21 theta_R_dot,
22 len_L_dot, 23 len_R_dot, 24 phi, 25 phi_dot
```

### 21ch（log10，21:44 版本）

```
0 theta_b, 1 theta_L, 2 theta_R, 3 len_L, 4 len_R, 5 F_L, 6 F_R,
7 s_dot, 8 Tw_L, 9 Tw_R, 10 s, 11 ref_pos, 12 wheel_v_L, 13 wheel_v_R,
14 flags, 15 phi, 16 phi_dot, 17 i_sd, 18 i_thb, 19 pitch_ref, 20 speed_err_limit
```

（21:44 之后代码又改过：ch11 改成目标速度、ch15/16 改成 LQR 虚拟腿矩、ch14 bit5
表示本拍 LQR 映射成功；那些改动还没有对应日志。）

## flags 位

- bit0: `int_on`（稳态积分接入）
- bit1/2: `on_ground_L/R`
- bit3: 交接完成（`started && alpha≥1`）
- bit4: 位置参考已锁存
- （新版 bit5: 本拍 LQR 输出映射成功，仅 21:44 之后的固件）

## 读取示例

```python
import numpy as np
d = np.genfromtxt('doc/logs/dbg_log8.csv', delimiter=',', names=True)
t = d['time_s']; sd = d['s_dot']; thb = d['theta_b']
```

## 新固件录波：34 × 1400

这是当前工作区固件的新布局，**不适用于上面的历史文件**。通道优先，float32 小端，总长 190400 字节（`0x2e7c0`），约保留最后 1.4 秒，采样间隔约 1 ms。精确地址随固件版本变化，导出时应使用对应 ELF 的符号表查询 `dbg_log` 和 `dbg_log_n`，不要沿用历史地址。采集前保存固件版本和参数。

| 通道 | 内容 |
|---|---|
| 0–7 | θb、左右腿角、左右腿长、左右腿长力、融合速度 |
| 8–14 | 左右轮矩命令、位置、速度参考、左右轮速、flags |
| 15–20 | 后处理后的左右虚拟腿摆矩、左右腿长参考（2026-12-09 起；此前为 i_sd、i_thb）、pitch_ref、速度误差限幅 |
| 21–26 | 俯仰角速度、左右腿摆速度、左右腿摆参考、位置参考 |
| 27–28 | LQR 使用的偏航角和角速度误差，已做符号转换、包角及限幅 |
| 29–33 | LQR 限幅前的左右轮矩和左右虚拟腿矩（含积分）、交接 alpha |

bit5 表示本拍 `OutputMap_Apply` 返回成功，仅该位为 1 时 15–16、27–32 有效；它不证明电机实际输出或后续没有保护。15–16 已经过交接混合与腿矩限制，但还不是腿长力补偿和关节映射后的关节矩。29–32 是这些处理之前的控制器原始输出。轮矩命令同样不是电机力矩反馈。通道未记录关节命令/反馈，因此不能完整重建最终执行链。

读取时先停止录波并确保缓冲和 `dbg_log_n` 属于同一时刻；计数在写样本前递增，若直接暂停 CPU 恰好停在写入中，该样本可能不完整。导出二进制时按对应版本 `dbg_log` 地址取 `0x2e7c0` 字节，并同时读取 uint32 的 `dbg_log_n`。仅有 bin 无法判断是否绕回及时间顺序。计数若发生 uint32 溢出，本解码方法不适用。掉电后 SRAM 是否保留取决于设备状态，不保证能读取。

```bash
python3 tools/chassis_model/decode_balance_log.py /tmp/新录波.bin --count 实际计数 --output /tmp/新录波.csv
```

输出不覆盖已有文件；`time_s` 从有效片段首样本起算，按约 1 ms 估算，不是绝对时间或逐拍实测周期。
