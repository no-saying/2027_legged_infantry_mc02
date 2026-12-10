# 上下板 CAN 通信协议（双板：云台板 ↔ 底盘板）

2026-12-10 定稿。CAN 标准帧固定 8 字节，按功能分成 3 + 3 个包；
结构体全部 `#pragma pack(1)` 且精确 8 字节，little-endian。

## 0. 总览

| ID | 方向 | 名称 | 周期 | 结构体 |
|---|---|---|---|---|
| 0x312 | 云台板 → 底盘板 | MOTION 运动指令 | 200 Hz | `Chassis_Ctrl_Motion_s` |
| 0x313 | 云台板 → 底盘板 | HEADING 航向/模式 | 100 Hz | `Chassis_Ctrl_Heading_s` |
| 0x314 | 云台板 → 底盘板 | AUX 辅助设置 | 50 Hz | `Chassis_Ctrl_Aux_s` |
| 0x311 | 底盘板 → 云台板 | STATE 运动/姿态反馈 | 100 Hz | `Chassis_Fb_State_s` |
| 0x315 | 底盘板 → 云台板 | LEG 腿部反馈 | 100 Hz | `Chassis_Fb_Leg_s` |
| 0x316 | 底盘板 → 云台板 | STATUS 状态反馈 | 100 Hz | `Chassis_Fb_Status_s` |

- 物理层：CAN1，1 Mbps，标准帧。
- 保留字段写 0；接收方忽略。
- 定点比例在各表注明。

## 1. 云台板 → 底盘板

### 0x312 MOTION（8 B，200 Hz）

| 偏移 | 类型 | 字段 | 单位 | 说明 |
|---|---|---|---|---|
| 0 | int16 | vx_mmps | mm/s | 前进速度指令（线上沿用云台板遥控符号，底盘取反后使用） |
| 2 | int16 | vy_mmps | mm/s | 横移速度指令（同上） |
| 4 | int16 | wz_mrads | 0.001 rad/s | 旋转角速度指令，逆时针为正 |
| 6 | uint8 | flags | — | bit0 急停；bit1 零力；bit2 手动跳跃请求；bit3 跳跃使能 |
| 7 | uint8 | seq | — | 递增序号，诊断用 |

### 0x313 HEADING（8 B，100 Hz）

| 偏移 | 类型 | 字段 | 说明 |
|---|---|---|---|
| 0 | int16 | yaw_rel_cdeg | 云台 yaw 相对角，0.01°；Follow 模式（13.11）的航向基准，与 offset_angle 同源 |
| 2 | uint8 | work_mode | `ChassisWorkMode_e`：0 Depart / 1 Follow / 2 Gyro |
| 3 | uint8 | chassis_mode | `chassis_mode_e`：0 ZERO_FORCE / 1 ROTATE / 2 NO_FOLLOW / 3 FOLLOW |
| 4 | uint8 | leg_mode | `chassis_mode_leg`：0 HANGOFF / 1 HANG / 2 JUMP |
| 5 | uint8 | flags | bit0 超电使能；bit1 UI 初始化；bit2 腿电源；bit3 反向 |
| 6 | uint16 | reserved | 0 |

> 工作模式由云台板的 `chassis_work_mode_req` 变量给出，操作手通道自行置位。

### 0x314 AUX（8 B，50 Hz）

| 偏移 | 类型 | 字段 | 单位 |
|---|---|---|---|
| 0 | uint8 | friction_mode | `friction_mode_e` |
| 1 | uint8 | peek_mode | `chassis_peek_mode` |
| 2 | uint8 | bullet_speed | `Bullet_Speed_e` |
| 3 | uint8 | reserved | 0 |
| 4 | uint16 | power_limit_w | W |
| 6 | uint16 | hang_height_mm | mm |

## 2. 底盘板 → 云台板

### 0x311 STATE（8 B，100 Hz）

| 偏移 | 类型 | 字段 | 单位 |
|---|---|---|---|
| 0 | int16 | vx_mmps | mm/s 实测 |
| 2 | int16 | wz_mrads | 0.001 rad/s 实测 |
| 4 | int16 | pitch_cdeg | 0.01°，抬头为正 |
| 6 | int16 | roll_cdeg | 0.01° |

### 0x315 LEG（8 B，100 Hz）

| 偏移 | 类型 | 字段 | 单位 |
|---|---|---|---|
| 0 | uint16 | len_l_mm | mm |
| 2 | uint16 | len_r_mm | mm |
| 4 | int16 | support_l_n | N |
| 6 | int16 | support_r_n | N |

### 0x316 STATUS（8 B，100 Hz）

| 偏移 | 类型 | 字段 | 说明 |
|---|---|---|---|
| 0 | uint16 | power_w | 当前功率 W |
| 2 | uint16 | limit_w | 功率限制 W |
| 4 | uint8 | mode | `ChassisMode_e` |
| 5 | uint8 | fault | `FaultLevel_e` |
| 6 | uint8 | flags | bit0 armed；bit1 左触地；bit2 右触地；bit3 估计有效；bit4 控制就绪；bit5 交接完成 |
| 7 | uint8 | supercap_pct | % |

## 3. 超时与失效

| 方向 | 包 | 超时 | 行为 |
|---|---|---|---|
| 云台→底盘 | 0x312 | 100 ms | 底盘 vx/vy/wz 归零 |
| 云台→底盘 | 0x313 | 200 ms | 底盘急停（仅在收到过模式包后生效，台架单底盘 USB 调试不受影响） |
| 底盘→云台 | 0x311… | 200 ms | 云台侧自行处理（当前只存入 `g_chassis_fb_*`） |

急停优先级：云台 MOTION 的 estop 位 / HEADING 的 ZERO_FORCE / 模式包超时 / 底盘 hard_stop，任一成立即 estop。

## 4. 代码位置

- 结构体与 ID：`application/robot_def.h`
- 云台板发送：`application/cmd/robot_cmd.c`
  - `chassisCANSendCommands()`：MOTION（电机任务 1 kHz 的 1/5 = 200 Hz）
  - `RobotCMDTask()`：HEADING + AUX（200 Hz 的 1/4 = 50 Hz）
  - 变量：`chassis_work_mode_req`（0/1/2）、`chassis_jump_request`、`chassis_jump_enable`
- 云台板接收：`g_chassis_fb_state / g_chassis_fb_leg / g_chassis_fb_status`
- 底盘板接收：`application/chassis/chassis_comm.c`
- 底盘板发送：`application/chassis/chassis_feedback.c`（100 Hz）

## 5. 备注

- 云台板暂存的速度仍是遥控/键鼠原始量，打包时按 `/6` 换算成 mm/s（键盘 ±12000 → ±2000 mm/s）。这是临时标定，后续按实际最大速度修改。
- 底盘侧目前把 vx/vy/wz 存进 `chassis.cmd`，Mature 参考仍走 USB 调试路径；接入实车命令时再切换到 `cmd` + 13.12 指令整形。
- 旧版 0x314/0x317 分别 14/10 字节，超过 CAN 8 字节且 CANComm MIXED 只处理 ≤8 字节，模式包实际从未被接收；本版已修复。
