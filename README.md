# 中州烛龙战队 · 2027 步兵轮腿

本项目由**中州烛龙战队**基于原框架修改，用于 2027 赛季 RoboMaster 步兵机器人的底盘（轮腿）控制。

---

## 项目起源

本框架基于 [NCHU 南昌航空大学洪鹰战队](https://gitee.com/LitzJ/basic_framework_mc02) 的开源代码改造而来，同时参考了 [湖南大学跃鹿战队](https://gitee.com/hnuyuelurm/basic_framework) 的基础框架设计。感谢他们的开源贡献。

## 开发环境

| 工具 | 说明 |
|------|------|
| STM32CubeMX | 硬件配置与代码生成 |
| VSCode | 主力编辑器 |
| Ozone | 调试工具 |
| Makefile + arm-none-eabi-gcc | 编译工具链（GNU Arm Embedded Toolchain，已验证 14.3 版本） |

开发流参考：[湖南大学基础框架教学](https://gitee.com/hnuyuelurm/basic_framework)

```bash
make -j8    # 产物: build/Basic_Framework_MC02.elf / .hex / .bin
```

## 新增功能

### 当前底盘状态

- **代码架构**：底盘代码已调整为分层结构，由底盘主任务协调控制流程，状态机、平衡控制、状态估计、输出映射和保护逻辑分别组织在独立模块中。
- **LQR 验证中**：十维 LQR、腿长增益调度及 MuJoCo/固件物理方向对齐仍在仿真与台架验证，参数和整车接管效果尚未完成实车验收。
- **台架起身目标**：当前固件目标为 190 mm 竖直投影高度 `h = l·cos(θ)`，该目标不表示最终腿长为 190 mm。

### 强化学习训练

- **phase2 平衡 Gymnasium 环境**：使用当前 CAD/MJCF 腿模型与本地 STL 资产，提供轮矩和虚拟髋矩动作、姿态/腿长/速度观测及 PPO 入门脚本。任务范围、依赖安装和仿真边界见 [RL 训练说明](tools/chassis_model/rl_training/README.md)。
- **可迁移训练包**：从当前工作树打包源码、模型资产和校验清单：`python3 tools/chassis_model/package_rl_environment.py`。

### 轮腿底盘

- **串联腿（相似五连杆）**：双腿独立变长，虚拟腿长/摆角由二维五次多项式正解与逆解，左右腿按 MJCF 分别标定；腿长环使用位置 PID、重力前馈、阻尼和起身突破力，抬升速度环保留为可选功能，默认关闭。
- **十维 LQR 平衡**：状态 `[s, s_dot, phi, phi_dot, theta_l, theta_l_dot, theta_r, theta_r_dot, theta_b, theta_b_dot]`，按腿长调度增益。当前增益表、模型与实车方向及完整起身接管仍在验证，验收状态见 [底盘交接记录](application/chassis/HANDOVER.md)。
- **起立 → 交接 → 平衡**：起立阶段腿长/摆角独立控制，双轮承重且姿态满足后以 300 ms 五次 smoothstep 软交接给 LQR；交接期带速度误差钳位与输出斜率限制，避免接管冲击。
- **解析模型生成链**：`tools/chassis_model/generate_model.py` 从 MJCF 扫描生成腿几何 poly3、质量/惯量、拉格朗日质量矩阵、十阶线性模型与静态前馈，公式与代码对照见 [doc/中州烛龙串联腿公式轨道.md](doc/中州烛龙串联腿公式轨道.md)。
- **虚拟力 → 关节力矩**：雅可比转置映射 + `k(l)` 腿长/摆角解耦补偿 + Stribeck 摩擦前馈，含过死点/关节限位保护；轮矩软件限 ±3 N·m、腿矩 ±12 N·m、关节 ±40 N·m。
- **状态估计**：虚拟腿正/逆运动学（含雅可比）、轮速 + IMU 卡尔曼滤波（速度与加速度零偏）、支撑力/触地/滑移观测。
- **保护与恢复**：腿长/摆角/关节域越界保护、异常分级、过死点自动恢复、稳态积分抗饱和与速度/俯仰误差钳位。
- **滚转与防翻**：独立滚转 PID 输出左右腿长差；防翻限速基于速度—角速度乘积与实测载荷转移。
- **分层状态机**：电源 / Mature / Recovery / Jump / Flight / 上台阶 / 过坎子状态机，检测、事件生成与优先级仲裁分离。
- **诊断日志**：AXI SRAM2 中 1 kHz × 20 通道 × 2.4 s 环形缓冲，故障自动冻结，可用 J-Link `savebin` 导出。

### 通用

- **通信 Buffer**：消除电控与视觉通信时因缺少时间戳导致的相位差，可保存变量 0~20 个周期的历史数据
- **功率限制**：对底盘输出进行功率约束，满足比赛规则要求
