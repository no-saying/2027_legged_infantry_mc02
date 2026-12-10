# 台架起身与 LQR 接管目标

## 1. 目标概述

验证整车从台架状态出发，在允许的初始腿摆角下完成**摆腿归中 → 伸腿起身 → LQR 接管恢复平衡**的完整闭环流程。当前固件起身目标为竖直投影高度 `h = l·cos(θ) = 190 mm`。

---

## 2. 初始工况

1. **台架高度**：车体（`base_link` 底面）支撑在高于地面 **130 mm** 的台架上。
2. **腿部初始状态**：双腿自然垂落到地面上，**不上力**（无主动出力）。
3. **初始摆角**：左右腿初始摆角 `θ_L`、`θ_R` **任意**（在机械干涉与安全限位允许范围内）。

---

## 3. 目标动作流程与验收标准

| 阶段 | 目标动作 | 关键要求 |
|---|---|---|
| **阶段 1：摆腿归中** | 将双腿从任意初始摆角摆回 `0°` | 左右腿平滑收敛到 `θ_L ≈ 0°`、`θ_R ≈ 0°`，过程无剧烈冲击、不与台架或车体干涉 |
| **阶段 2：伸腿站起** | 竖直投影高度升至 **190 mm**（`h = l·cos(θ) = 0.190 m`） | 双腿承重后继续升高，完成离架并由 LQR 接管 |
| **阶段 3：LQR 接管** | 切换/过渡到 LQR 闭环控制 | LQR 接管后不倾倒，俯仰角、腿摆角与车速收敛并维持直立平衡 |

---

## 4. 对应代码与参考文档

- **仿真全流程脚本**：`tools/chassis_model/sim_balance.py`（`run_bench_standup`）
- **固件底盘状态机与控制**：
  - `application/chassis/state_machine/fsm_recovery.c`
  - `application/chassis/state_machine/fsm_mature.c`
  - `application/chassis/balance_task/standup_handover.c`
  - `application/chassis/balance_task/leg_length_ctrl.c`
- **当前问题与交接记录**：
  - `tools/chassis_model/LQR_IDENTIFICATION_HANDOVER.md`
  - `application/chassis/HANDOVER.md`
