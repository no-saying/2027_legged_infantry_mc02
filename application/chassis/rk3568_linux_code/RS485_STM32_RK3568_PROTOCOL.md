# STM32 ↔ RK3568 RS485 通信协议

## 1. 设计目标

- 物理层：半双工 RS485，两线 A/B，共地，总线两端各 120 Ω 终端电阻，必要时增加 fail-safe 偏置。
- 角色划分：
  - **STM32**：主站 / 发起方，负责握手、周期发送状态帧、总线时序调度。
  - **RK3568**：从站 / 应答方，只在收到 STM32 请求后的固定窗口内回复。
- 方向控制：
  - **STM32**：USART2/USART3 已使用 `HAL_RS485Ex_Init` 硬件自动 DE（当前固件 USART2 为 PD5 TX / PD6 RX / PD4 DE，USART3 为 PD8 TX / PD9 RX / PB14 DE）。
  - **RK3568**：软件手动控制 DE/RE GPIO，发送前拉高、发送完成后拉低。
- 通信目标：
  - 离线阶段：STM32 每 100 ms 发送一次确认帧，RK3568 在线则应答，握手成功后进入周期通信。
  - 在线阶段：100 Hz 双向周期通信，STM32 发送底盘状态，RK3568 返回腿长 MPC 的左右支撑力。

> 当前 STM32 Cube 配置中 USART2/USART3 波特率为 4 Mbps。RK3568 侧为手动 GPIO 切方向，4 Mbps 下单字节仅 2.5 µs，Linux 调度和 GPIO 翻转难以保证收发切换时序。建议统一改为 **460800 bps**，稳定后可尝试 921600 bps。

## 2. 串口参数

| 参数 | 值 |
|---|---|
| 波特率 | 460800 bps（推荐初始值；可降至 230400 / 115200，或升至 921600） |
| 数据位 | 8 |
| 校验 | 无 |
| 停止位 | 1 |
| 流控 | 无 |
| 传输模式 | 半双工 RS485，同一时刻只允许一个发送方 |
| 字节序 | 小端 |
| 结构体对齐 | 1 字节（`#pragma pack(1)`） |

## 3. 链路状态机

### 3.1 状态定义

| 状态 | STM32 行为 | RK3568 行为 |
|---|---|---|
| OFFLINE | 每 100 ms 发送 `HELLO_REQ`，等待 `HELLO_ACK` | DE 拉低，监听 `HELLO_REQ` |
| ONLINE | 每 10 ms 发送 `STATE`，等待 `MPC_FORCE` | 收 `STATE` 后运行 MPC，在应答窗口回 `MPC_FORCE` |
| FALLBACK | 本地控制继续运行，不使用 MPC 力输出 | 停止回复，DE 拉低，等待重新握手 |

### 3.2 握手流程

1. STM32 上电或判定 RK 离线后，每 **100 ms** 发送 `HELLO_REQ`。
2. RK3568 收到 CRC 正确、版本匹配的 `HELLO_REQ` 后，在应答窗口内发送 `HELLO_ACK`，回显 `session_id`。
3. STM32 收到合法 `HELLO_ACK` 且 `session_id` 匹配后进入 ONLINE 状态。
   - 调试阶段可接受第一次成功应答；
   - 产品阶段建议连续 2 次握手成功再进入 ONLINE，降低误触发概率。
4. RK3568 发送 ACK 后等待 100 Hz `STATE` 帧；若 30~50 ms 内没有收到合法 `STATE`，退回 OFFLINE 并继续监听。
5. STM32 每次上电生成或递增一个 `uint16_t session_id`，用于过滤上一轮残留帧以及两侧重启场景。

### 3.3 在线周期时序（100 Hz，周期 10 ms）

MPC 与功率辨识共用同一 RS485 串口时，按下面的固定窗口分配。功率帧不单独占用
一次方向切换，而是跟在同一方向的 MPC 帧后面连续发送（同一 DE 高电平窗口内）。

| 时间（相对周期起点） | 发送方 | 动作 |
|---|---|---|
| 0 ~ 2 ms | STM32 | **STM32 TX 窗口**：每周期发送 `STATE`；每 5 个周期（20 Hz）在 `STATE` 后紧接着发送 `POWER_TELEM`，两帧拼成一次连续发送，DE 保持高，不额外切换 |
| 2 ~ 3 ms | RK3568 | 解析收到的帧；`STATE` 运行 LMPC；若收到 `POWER_TELEM` 则更新功率采样缓存，按 20 Hz 执行一次 RLS/保存任务 |
| 3 ~ 7 ms | RK3568 | **RK3568 TX 窗口**：每周期先回复 `MPC_FORCE`；若 `POWER_MODEL` 到期（1 Hz 或参数更新），紧接着在同一 DE 高窗口内发送 `POWER_MODEL`；发完等待 UART 发空后 DE 拉低 |
| 7 ~ 10 ms | 双方 | 总线保护间隔，双方均为接收态；STM32 最迟 8 ms 判定 Reply 超时 |
| 10 ms | STM32 | 下一周期开始，发送下一次 `STATE` |

窗口约束：

- `MPC_FORCE` 的优先级高于 `POWER_MODEL`；如果 RK 计算/发送已经接近 7 ms 截止时间，
  放弃本拍 `POWER_MODEL`，顺延到下一周期，不能挤占下一周期 STM32 的 `STATE` 窗口；
- STM32 在 TX 窗口发送 `STATE + POWER_TELEM` 时，应准备为一个连续 DMA 发送缓冲，
  避免两次单独启动 DMA 导致硬件 DE 重新翻转；
- RK3568 在 TX 窗口发送 `MPC_FORCE + POWER_MODEL` 时，只拉高一次 DE，连续写完两帧，
  等发送真正完成后统一拉低 DE；
- STM32 接收端按流式解析，允许在同一个 RX 窗口连续收到 `MPC_FORCE` 和 `POWER_MODEL` 两帧；
- 离线握手阶段不发送功率帧，只在 ONLINE 状态按上述窗口发送。

### 3.4 超时与异常处理

| 侧 | 判据 | 行为 |
|---|---|---|
| STM32 | 连续 3 个周期（约 30 ms）没有合法 `MPC_FORCE`，或 `req_seq` 不匹配 | 判定 RK 离线，进入 FALLBACK，停止采用 MPC 力，恢复每 100 ms `HELLO_REQ` |
| STM32 | 收到 `MPC_FORCE.flags` 中 valid 或 converged 为 0 | 本周期不使用 MPC 输出，按本地控制兜底 |
| RK3568 | 连续 3 个周期没有合法 `STATE`，或距上次合法 STATE 超过 30 ms | 进入 OFFLINE，停止发送，DE 拉低，等待重新握手 |
| RK3568 | 当前时间已接近回复截止时间（例如距周期起点超过 6~8 ms） | 放弃本轮回复，禁止晚发，避免与下一帧 STATE 冲突 |
| RK3568 | LMPC 求解失败、输入非法或耗时超限 | 回复 `flag.valid=0`，或置 fallback 请求位；STM32 回退本地控制 |

## 4. 帧格式

### 4.1 通用帧头

所有帧采用固定结构：

| 偏移 | 长度 | 字段 | 说明 |
|---:|---:|---|---|
| 0 | 2 | sync | 固定 `0xA5 0x5A` |
| 2 | 1 | version | 协议版本，初始 `0x01` |
| 3 | 1 | msg_type | 消息类型 |
| 4 | 1 | seq | 发送序号，0~255 循环 |
| 5 | 1 | payload_len | 负载字节数 |
| 6 | N | payload | 负载数据 |
| 6+N | 2 | crc16 | CRC-16/CCITT-FALSE，小端 |

- CRC 计算范围：从 `version` 到 `payload` 最后一个字节，即偏移 2 开始，长度 `4 + payload_len`。
- 总帧长 = `8 + payload_len`。
- 接收端按“查找 sync → 校验 version/msg_type/payload_len → 收满 payload+CRC → 校验 CRC”的状态机解析。
- 不需要字节填充；若帧损坏或长度异常，丢弃并重新搜索 sync。

### 4.2 消息类型

| msg_type | 方向 | 名称 | 周期 | 负载长度 | 总帧长 |
|---:|---|---|---:|---:|---:|
| `0x10` | STM32 → RK3568 | `HELLO_REQ` | 100 ms（离线时） | 8 B | 16 B |
| `0x11` | RK3568 → STM32 | `HELLO_ACK` | 应答 | 8 B | 16 B |
| `0x01` | STM32 → RK3568 | `STATE` | 10 ms（100 Hz） | 24 B | 32 B |
| `0x02` | RK3568 → STM32 | `MPC_FORCE` | 10 ms（100 Hz） | 16 B | 24 B |
| `0x03` | STM32 → RK3568 | `POWER_TELEM` | 50 ms（20 Hz） | 16 B | 24 B |
| `0x04` | RK3568 → STM32 | `POWER_MODEL` | 1 Hz 或参数变化时 | 32 B | 40 B |

## 5. 负载定义

### 5.1 `HELLO_REQ`（STM32 → RK3568，8 字节）

| 偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | uint32 | stm32_ms | STM32 毫秒时间戳 |
| 4 | uint16 | session_id | 本次连接的会话号 |
| 6 | uint8 | flags | 预留；bit0 可表示 STM32 急停状态 |
| 7 | uint8 | reserved | 0 |

### 5.2 `HELLO_ACK`（RK3568 → STM32，8 字节）

| 偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | uint32 | rk_ms | RK3568 毫秒时间戳 |
| 4 | uint16 | session_id | 回显 STM32 的 session_id |
| 6 | uint8 | flags | bit0 RK ready；bit1 MPC ready；bit2 fault |
| 7 | uint8 | reserved | 0 |

### 5.3 `STATE`（STM32 → RK3568，24 字节）

| 偏移 | 类型 | 字段 | 比例 / 单位 |
|---:|---|---|---|
| 0 | uint32 | stm32_ms | ms |
| 4 | int16 | roll_mrad | 0.001 rad |
| 6 | int16 | roll_rate_mrads | 0.001 rad/s |
| 8 | int16 | height_0p1mm | 0.1 mm |
| 10 | int16 | height_rate_0p1mms | 0.1 mm/s |
| 12 | int16 | height_ref_0p1mm | 目标高度，0.1 mm |
| 14 | int16 | pitch_mrad | 0.001 rad，可选诊断 |
| 16 | int16 | pitch_rate_mrads | 0.001 rad/s，可选诊断 |
| 18 | uint16 | flags | 状态位，见下表 |
| 20 | int16 | leg_len_l_0p1mm | 左腿长，0.1 mm |
| 22 | int16 | leg_len_r_0p1mm | 右腿长，0.1 mm |

`STATE.flags` 定义：

| 位 | 含义 |
|---:|---|
| 0 | 状态/估计器有效 |
| 1 | 左轮触地 |
| 2 | 右轮触地 |
| 3 | 急停 / hard_stop |
| 4 | 当前为 MATURE 模式 |
| 5 | 起身交接完成 |
| 6 | 允许 RK 使用 MPC 输出 |
| 7~15 | 保留，写 0 |

### 5.4 `MPC_FORCE`（RK3568 → STM32，16 字节）

| 偏移 | 类型 | 字段 | 比例 / 单位 |
|---:|---|---|---|
| 0 | uint32 | rk_ms | ms |
| 4 | int16 | force_left_cN | 0.01 N |
| 6 | int16 | force_right_cN | 0.01 N |
| 8 | uint16 | flags | 状态位，见下表 |
| 10 | uint16 | solve_time_us | 本周期求解耗时，µs（超过 65535 饱和） |
| 12 | uint8 | req_seq | 回显当前 STATE 帧的 seq |
| 13 | uint8 | reserved | 0 |
| 14 | uint16 | reserved2 | 0 |

`MPC_FORCE.flags` 定义：

| 位 | 含义 |
|---:|---|
| 0 | RK 在线且结果有效 |
| 1 | MPC 求解收敛 |
| 2 | 力限幅 / 变化率饱和 |
| 3 | 请求 STM32 回退本地控制 |
| 4 | RK 急停 |
| 5~15 | 保留，写 0 |

STM32 采用 MPC 力的条件：

- CRC 校验通过；
- `req_seq == 当前 STATE 帧 seq`；
- `flags.bit0 == 1`；
- `flags.bit1 == 1`；
- `flags.bit3 == 0`、`flags.bit4 == 0`；
- 回复时间未超过应答超时窗口；
- RK 时间戳或帧序号表明数据是新鲜的。

任一条件不满足时，STM32 保持本地控制兜底，不直接跳变到 MPC 力。

### 5.5 `POWER_TELEM`（STM32 → RK3568，16 字节）

周期 20 Hz（每 5 个 10 ms 周期发送一次），用于 RK3568 在线功率模型辨识。

| 偏移 | 类型 | 字段 | 比例 / 单位 |
|---:|---|---|---|
| 0 | uint32 | stm32_ms | ms |
| 4 | int16 | v_mmps | 底盘前进速度，mm/s |
| 6 | int16 | omega_mrads | 偏航角速度，0.001 rad/s |
| 8 | int16 | power_0p1w | 实测底盘电功率，0.1 W（有符号，支持回馈） |
| 10 | uint16 | referee_limit_0p1w | 裁判系统功率上限，0.1 W |
| 12 | uint16 | buffer_energy_0p1j | 裁判缓冲能量，0.1 J；0xFFFF 表示未知 |
| 14 | uint8 | supercap_energy_pct | 超级电容剩余能量，0~100 % |
| 15 | uint8 | flags | 有效位，见下表 |

`POWER_TELEM.flags`：

| 位 | 含义 |
|---:|---|
| 0 | v 有效 |
| 1 | omega 有效 |
| 2 | power 测量有效（超电/裁判功率数据可信） |
| 3 | referee_limit 有效 |
| 4 | buffer_energy 有效 |
| 5 | supercap_energy_pct 有效 |
| 6 | STM32 本地功率模型已从 RK 更新 |
| 7 | 保留，写 0 |

功率来源优先使用超级电容 `0x2C9` 的电机侧总功率 `power_0p1w`；若不可用则根据
裁判/母线功率填充。`power_0p1w` 和 `v_mmps/omega_mrads` 应在 STM32 端先做低通
或窗口平均，避免把落地冲击、超电瞬态和换向尖峰直接交给 RLS。

### 5.6 `POWER_MODEL`（RK3568 → STM32，32 字节）

频率 1 Hz，或 RK 辨识参数更新且验证通过时立即发送。帧内系数使用 IEEE-754
float32、小端。

| 偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | uint32 | rk_ms | RK3568 毫秒时间戳 |
| 4 | float32 | c0 | 常数项 W |
| 8 | float32 | c5 | \|v\| 项 |
| 12 | float32 | c6 | \|omega\| 项 |
| 16 | float32 | c7 | v^2 项 |
| 20 | float32 | c8 | omega^2 项 |
| 24 | float32 | c11 | \|v*omega\| 项 |
| 28 | uint16 | flags | 有效/状态位 |
| 30 | uint16 | model_version | 模型版本号，每次参数更新递增 |

`POWER_MODEL.flags`：

| 位 | 含义 |
|---:|---|
| 0 | 模型有效 |
| 1 | 本次为新加载/新更新模型 |
| 2 | 来自 RK 半持久化存储（warm start） |
| 3 | RK 检测到模型异常，请求 STM32 使用默认占位模型 |
| 4~15 | 保留，写 0 |

STM32 收到合法 `POWER_MODEL` 后调用 `PowerLimit_SetModelFromRk(model, now_ms)`
更新本地 6 项模型并刷新 RK 模型心跳时间：

- CRC/帧长错误：丢弃该帧，不更新模型；
- 系数非法（非有限、任意系数为负）：拒绝并**立即退回本地默认占位模型**，
  置 `model_fallback=1`；
- 超过 `POWER_LIMIT_RK_MODEL_TIMEOUT_MS`（默认 5000 ms）没有新的有效
  `POWER_MODEL`：看门狗自动退回本地默认占位模型并置 `model_fallback=1`。

## 6. 带宽和时序估算

在线阶段：

- `STATE`：32 B × 100 = 3.2 KB/s
- `MPC_FORCE`：24 B × 100 = 2.4 KB/s
- `POWER_TELEM`：24 B × 20 = 0.48 KB/s
- `POWER_MODEL`：40 B × 1 = 0.04 KB/s
- 合计：约 **6.1 KB/s**

按 UART 8N1 每字节 10 bit：

\[
6.1\ \mathrm{KB/s} \times 10 \approx 61\ \mathrm{kbit/s}
\]

| 波特率 | 原始带宽占用 |
|---:|---:|
| 115200 | ~53% |
| 230400 | ~27% |
| **460800** | **~13%** |
| 921600 | ~7% |

460800 下单帧时间：

- `STATE` 32 B：约 0.69 ms
- `MPC_FORCE` 24 B：约 0.52 ms
- `POWER_TELEM` 24 B：约 0.52 ms
- `POWER_MODEL` 40 B：约 0.87 ms

功率帧与 MPC 同向拼接时：

- 20 Hz 功率周期 STM32 发送：`STATE + POWER_TELEM` 约 1.21 ms，在 0~2 ms 窗口内；
- RK 回复：`MPC_FORCE + POWER_MODEL` 约 1.39 ms，在 3~7 ms 窗口内；
- 加 RK 解析、LMPC 求解、手动 DE 切换和保护时间，10 ms 周期余量充足。

离线握手每 100 ms 只有 16 B，带宽可忽略。

## 7. RK3568 手动 DE 收发流程

RK3568 默认 DE 拉低，处于接收状态；建议由单独线程或高优先级进程管理串口和 DE GPIO。

发送流程：

1. 完整接收并校验一帧 `STATE`；
2. 检查是否仍在回复窗口内；
3. 运行 LMPC，得到左右支撑力；
4. DE 拉高；
5. 写完整帧到串口；
6. 等待 UART 真正发完（`tcdrain()` 或轮询 `TIOCOUTQ`），而不是只写完内核缓冲区；
7. 再等待 1~2 个字节时间或约 50~100 µs 保护时间；
8. DE 拉低，切回接收；
9. 如果已经接近回复截止时间，直接放弃本轮发送，避免和下一周期冲突。

注意事项：

- 不能在 DE 为高时接收其他节点数据；
- 不要使用带缓冲的 `stdio` 发送，直接写串口 fd；
- 不要在多个线程中并发写同一个串口；
- 建议记录 `rk_ms`、`seq`、超时计数、CRC 错误计数、收发窗口超时计数。

## 8. STM32 硬件自动 DE 注意事项

当前 STM32 USART2/USART3 采用 `HAL_RS485Ex_Init`，需要确认：

1. 串口波特率统一改为协议选定值（建议 460800），不要保持 4 Mbps；
2. 外部 RS485 收发器的 DE 极性与 `UART_DE_POLARITY_HIGH` 一致；
3. 空闲时 DE 必须为接收状态；
4. 发送期间使用 DMA TX，接收使用 DMA + IDLE 或逐字节中断接收；
5. 发送完成后再进入接收窗口，不要在 TX 业务未结束时重新启动 TX；
6. 如出现最后一字节被截断，调整 DE 断言/释放延迟（DEAT/DEDT 或硬件时序）；
7. 协议层解析必须带帧长度、CRC 和超时丢弃，避免半帧/残帧卡死状态机。

## 9. 示例 C 结构体骨架（STM32 侧）

```c
#pragma pack(1)

typedef struct {
    uint8_t  sync[2];       /* 0xA5, 0x5A */
    uint8_t  version;       /* 0x01 */
    uint8_t  msg_type;
    uint8_t  seq;
    uint8_t  payload_len;
    uint8_t  payload[64];
    uint16_t crc16;         /* CRC-16/CCITT-FALSE, little endian */
} Rs485Frame_t;

typedef struct {
    uint32_t stm32_ms;
    int16_t  roll_mrad;
    int16_t  roll_rate_mrads;
    int16_t  height_0p1mm;
    int16_t  height_rate_0p1mms;
    int16_t  height_ref_0p1mm;
    int16_t  pitch_mrad;
    int16_t  pitch_rate_mrads;
    uint16_t flags;
    int16_t  leg_len_l_0p1mm;
    int16_t  leg_len_r_0p1mm;
} Rs485StatePayload_t;      /* 24 bytes */

typedef struct {
    uint32_t rk_ms;
    int16_t  force_left_cN;
    int16_t  force_right_cN;
    uint16_t flags;
    uint16_t solve_time_us;
    uint8_t  req_seq;
    uint8_t  reserved;
    uint16_t reserved2;
} Rs485MpcForcePayload_t;   /* 16 bytes */

#pragma pack()
```

编译期建议增加静态断言：

```c
_Static_assert(sizeof(Rs485StatePayload_t) == 24, "STATE payload size");
_Static_assert(sizeof(Rs485MpcForcePayload_t) == 16, "MPC_FORCE payload size");
```

## 10. 推荐默认参数汇总

| 项目 | 默认值 |
|---|---|
| 波特率 | 460800 8N1 |
| 握手周期 | 100 ms（仅离线阶段） |
| 握手应答超时 | 50 ms |
| 在线周期 | 10 ms（100 Hz） |
| 在线回复截止 | 周期起点后 8 ms |
| STM32 TX 窗口 | 0~2 ms（STATE；20 Hz 时追加 POWER_TELEM） |
| RK3568 TX 窗口 | 3~7 ms（MPC_FORCE；到期时追加 POWER_MODEL） |
| 周期间保护间隔 | 7~10 ms（3 ms） |
| POWER_TELEM 周期 | 20 Hz（每 5 个 10 ms 周期） |
| POWER_MODEL 周期 | 1 Hz 或模型更新且验证通过时 |
| STM32 判定 RK 离线 | 30 ms（连续 3 周期失败） |
| RK 判定 STM32 离线 | 30 ms 无合法 STATE |
| 帧头 | `0xA5 0x5A` |
| CRC | CRC-16/CCITT-FALSE，覆盖 version~payload |
| session_id | STM32 上电生成/递增 uint16，RK 回显 |
| 协议版本 | 0x01 |


## 11. 退化与本地兜底机制

### 11.1 STM32 本地兜底

- 上电或 RK3568 未上线：`PowerLimit_Init()` 使用固件内默认占位 6 项模型，
  本地功率限制照常工作；不等待 RK 模型。
- RK3568 通信未通、握手超时或 `POWER_MODEL` 超过 5 s 未刷新：
  `PowerLimit_Tick()` 自动恢复默认占位模型，置 `model_fallback=1`。
- RK 下发的 `POWER_MODEL` 系数非法：立即恢复默认占位模型，不采用可疑参数。
- 裁判系统功率上限无效：退回 0x314 辅助包 `power_limit_w`；两者都无效时退回
  90 W 默认上限。
- 超级电容能量/0x2C7 无效：`energy_valid=0`，按 `E_conv=50%` 计算，即
  `P_max` 先按裁判上限处理，不做错误的能量上浮/下压。
- 裁判 `buffer_energy` 无效：跳过 5 J 危险能量线逻辑。
- 姿态异常、故障等级达到 DANGEROUS、急停或未 arm：`allow_derate=0`，
  `lambda` 强制为 1，优先保证平衡/恢复，不做速度降额。
- MPC：STM32 只在 `MPC_FORCE` 的 CRC、`req_seq`、valid/converged 标志、
  回复窗口全部有效时使用；否则本周期忽略，继续使用本地腿长/LQR 控制。
  不会因为 RK 超时进入阻塞等待或输出最后一份过期力。

### 11.2 RK3568 侧兜底

- RS485 未握手成功：不发 `POWER_MODEL`、不发 `MPC_FORCE`，保持 DE 低电平监听。
- 收到非法 `STATE` 或 `POWER_TELEM`：丢弃该帧，不更新 LMPC 状态和功率采样。
- `STATE` 超时：RK 停止发送回复，退回 OFFLINE 等下一次 `HELLO_REQ`；
  STM32 侧 30 ms 无有效回复后自动进入本地控制兜底。
- LMPC 求解失败、输入 NaN/超时：回复 `MPC_FORCE.flags.valid=0`（或回退请求位），
  STM32 本周期忽略该输出。
- 功率辨识：非法/异常新息样本丢弃；参数更新后滚动 RMSE 明显变差时回退上一条参数。
- 半持久化文件损坏、CRC 错误、config_hash 不匹配或参数非法：拒绝加载，
  使用固件/RK 内置默认模型。
- 功率模型参数更新后需要重新验证，只有验证通过才更新 `POWER_MODEL`；
  否则继续发送上一条已验证模型或保持静默，让 STM32 使用本地默认模型。

### 11.3 控制安全优先级

1. 平衡/防翻/恢复安全（姿态异常时不做功率降额）；
2. 本地腿长/LQR 平衡与本地功率模型兜底；
3. MPC 力输出（仅在链路新鲜、有效且非回退标志时采用）；
4. RK3568 在线功率辨识/持久化提示（不阻塞安全控制）。
