# leg_mpc

RK3568 Linux 端线性模型预测控制器（LMPC），用于统一控制轮足底盘的车身高度
`H` 和横滚角 `roll`，输出左右腿支撑力参考。参考思路来自山东理工大学开源文档：
MPC 以 100 Hz 运行，车身 pitch 平衡仍由下位机 1 kHz 的 LQR + LESO 负责。

## 文件

- `leg_mpc.hpp/.cpp`：模型线性化、预测矩阵、代价函数、约束和内置 ADMM QP 求解器
- `test_leg_mpc.cpp`：自包含闭环仿真测试
- `CMakeLists.txt`：Linux CMake 构建

不依赖 Eigen/qpOASES，使用 C++17 标准库实现，方便直接交叉编译到 RK3568。
如果后续 RK3568 上已有 qpOASES，也可以保留本类的模型/约束构建，把
`build_qp_solver/solve_impl` 中的 ADMM 部分替换成 qpOASES。

## 模型

状态：

```
x = [roll, roll_rate, height, height_rate]^T
```

输入为左右支撑力相对静止平衡力 `F_eq = M*g/2` 的偏差：

```
u = [F_left - F_eq, F_right - F_eq]^T
F_actual = F_eq + u
```

连续模型（在 `roll = 0` 附近线性化）：

```
I_roll * roll_ddot = (F_right - F_left) * half_track
M * height_ddot = (F_left + F_right - M*g) - b * height_dot
```

离散化采用文档中的前向欧拉近似：

```
A_d = I + A * Ts
B_d = B * Ts
Ts = 0.01 s (100 Hz), horizon N = 15 (预测 0.15 s)
```

默认参数按参考文档：`M=26 kg, I=0.64, R=0.16 m, b=8, Ts=0.01, N=15`。
**部署到实车时必须按整车实际质量（包含云台/弹丸）和标定的支撑力/roll 惯量修改
`Config`。**

## 代价与约束

- 状态参考：`[0, 0, height_ref, 0]`
- 二次代价：`sum(e^T Q e + u^T R u) + terminal_scale * e_N^T Q e_N`
- 约束：
  - `force_min <= F_left/F_right <= force_max`
  - `|F_k - F_{k-1}| <= max_force_step`，第一步相对传入的 `previous_force`
  - `previous_force` 会先钳位到 `[force_min, force_max]`，保证第一步约束集合可行
- 输出前再次钳位到力限幅和变化率限幅，作为下位机安全兜底

## API 用法

```cpp
#include "leg_mpc.hpp"

using namespace chassis::leg_mpc;

Config cfg;
cfg.mass = 19.1;          // 实车总质量，按实际修改
cfg.roll_inertia = 0.64;
cfg.half_track = 0.16;
cfg.q_height = 4000.0;

LegMpc mpc(cfg);

// 100 Hz 循环
State state;
state.roll = measured_roll;
state.roll_rate = measured_roll_rate;
state.height = measured_height;
state.height_rate = measured_height_rate;

auto out = mpc.solve(state, height_ref);
// out.force_left / out.force_right -> 发给下位机支撑力参考
```

连续调用时建议把上一拍实际下发的左右支撑力作为 `previous_force` 传入：

```cpp
auto out = mpc.solve(state, height_ref, {prev_left, prev_right});
```

这样第一步的变化率约束与上下位机实际执行值一致。若状态非法（NaN/Inf），
`LegMpc` 会返回钳位后的上一拍力并置 `converged=false`。

## 与当前 STM32 底盘的对接

- `height`：由两条腿的竖直投影得到，例如
  `H = 0.5*(l_L*cos(theta_L) + l_R*cos(theta_R))`（按本车实际腿长/摆角定义）
- `roll` / `roll_rate`：来自底盘 IMU / 姿态估计
- `force_left/force_right`：左右腿的期望法向支撑力。本车腿控制的力控链路
  有气弹簧补偿和支撑力前馈，需要把该目标转换成腿长环/虚拟轴向力前馈，
  并考虑气弹簧力（或在下游做相减）
- 力上下限应按照本车关节力矩上限、气弹簧外撑力和机械限幅重新标定，不能直接
  照搬文档的 20~150 N
- MPC 只负责 100 Hz 的慢环高度/roll；pitch 平衡、LQR+LESO、1000 Hz 腿长环
  仍保留在 STM32 固件里

## 构建和测试

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure
# 或
./build/test_leg_mpc
```

测试包含：平衡点、车身高度阶跃、roll 初始偏差、roll 速度扰动、大高度阶跃下的
力限幅/变化率约束、非法配置检查。
