# power_ident

RK3568 Linux 端底盘功率模型在线辨识模块，实现：

- 6 项稳态功率模型；
- 带遗忘因子的递归最小二乘（RLS）；
- 静止/低激励门控、异常新息门控、滚动 RMSE 退化回退；
- 非负物理系数约束；
- 双槽 CRC32 + 原子写的半持久化存储；
- 与 STM32 RS485 `POWER_TELEM` / `POWER_MODEL` 协议对应的服务接口。

不依赖外部库，C++17 标准库实现。

## 文件

- `power_model.hpp/.cpp`
  - `PowerModel6` 及预测函数
  - 默认占位系数来自参考文档附录，后续用辨识结果替换
- `rls_estimator.hpp/.cpp`
  - 带遗忘因子 RLS 和配置
  - 激励不足时不更新
  - 异常新息门控
  - 滚动 RMSE 明显变差时回退本次更新
  - 对外发布模型时对系数做非负/上限钳位
- `model_store.hpp/.cpp`
  - `power_model_a.bin` / `power_model_b.bin` 双槽
  - 100 字节定长二进制记录：magic/version/config_hash/generation/timestamp/sample_count/rmse/6 系数/CRC32
  - 临时文件 + `fsync` + `rename` 原子写
  - 读取时校验 magic、格式版本、CRC、`config_hash`、系数非负和有限值，优先取 generation 最新的有效槽
- `power_ident_service.hpp/.cpp`
  - 接收 20 Hz `PowerTelemetry`（对应 RS485 `POWER_TELEM`）
  - 对 v/omega/power 做一阶低通（默认时间常数 0.3 s）
  - 调用 RLS，周期性半持久化
  - 提供当前模型、状态计数、强制保存、加载持久化、回退默认模型接口
- `test_power_ident.cpp`
  - RLS 收敛、遗忘跟踪、低激励/异常值门控、双槽存储和损坏回退、服务与半持久化测试

## 默认参数

`RlsConfig` 默认：

- `forgetting_factor = 0.995`
- `prior_variance = 1e4`
- `covariance_max = 1e8`
- `min_excite_v = 0.10 m/s`
- `min_excite_omega = 0.15 rad/s`
- `outlier_sigma = 5.0`
- `outlier_floor_w = 60 W`
- `rmse_window = 100`
- `enable_rmse_rollback = true`
- `rmse_degrade_factor = 2.0`
- `rmse_degrade_floor_w = 5 W`

`PowerIdentConfig` 默认：

- `filter_tau_s = 0.3 s`
- `max_abs_v_mps = 10`
- `max_abs_omega_radps = 30`
- `max_abs_power_w = 3000`
- `required_telemetry_flags = 0x0007`（v/omega/power 有效位）
- `persist_interval_ms = 60000`
- `persist_min_l1_change = 0.05`

## 使用示例

```cpp
#include "power_ident_service.hpp"

using namespace chassis::power_ident;

PowerIdentConfig cfg;
cfg.store_directory = "/var/lib/chassis_power";
cfg.config_hash = ModelStore::fnv1a64("robot_cfg_v1");
cfg.rls.forgetting_factor = 0.995;

PowerIdentService svc(cfg);  // 自动尝试加载半持久化模型

// 收到 RS485 POWER_TELEM 后（20 Hz）：
PowerTelemetry t;
t.stm32_ms = ...;
t.v_mps = v_mmps * 0.001;
t.omega_radps = omega_mrads * 0.001;
t.power_w = power_0p1w * 0.1;
t.flags = ...;  // bit0 v, bit1 omega, bit2 power
auto result = svc.on_telemetry(t);

// 当前模型用于生成 RS485 POWER_MODEL 或本地功率预测：
const PowerModel6& model = svc.model();
```

### 与 RS485 协议对应

- `POWER_TELEM`（STM32→RK3568，20 Hz）：
  - `v_mmps` → `v_mps = v_mmps / 1000.0`
  - `omega_mrads` → `omega_radps = omega_mrads / 1000.0`
  - `power_0p1w` → `power_w = power_0p1w * 0.1`
  - flags 的 bit0/1/2 作为 `PowerTelemetry.flags` 的低 3 位
- `POWER_MODEL`（RK3568→STM32，1 Hz 或更新时）：
  - 使用 `svc.model()` 的 `c0,c5,c6,c7,c8,c11`
  - 系数以 IEEE-754 float32、小端写入协议帧
- 功率测量优先使用超级电容 `0x2C9` 的 `MotorPowerW`（int32，÷100 W），并通过 `get_supercap_power_online_state()` 判断 0x2C9 在线

## 半持久化策略

- 运行中参数在 RAM 内持续更新；
- 周期达到 `persist_interval_ms` 且参数 L1 变化超过 `persist_min_l1_change` 才保存；
- `save_now()` 可强制落盘；
- 两个槽交替写，最新有效槽优先加载，单槽损坏自动回退另一个槽；
- 文件损坏、CRC 错误、`config_hash` 不匹配、系数非法或 RMSE 非法时拒绝加载；
- 加载失败或运行异常时使用 `PowerModel6::default_placeholder()` 兜底。

## 构建和测试

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
./build/test_power_ident
```

测试覆盖：

- 无噪声 RLS 收敛到真实 6 项系数；
- 参数变化后遗忘因子跟踪；
- 静止不激励门控；
- 5000 W 异常新息拒绝；
- 非法系数拒绝；
- 双槽保存/加载/单槽损坏回退/config hash 不匹配；
- 服务在线辨识、保存、重启加载和非法遥测拒绝。
