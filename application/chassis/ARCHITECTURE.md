# 串联腿底盘控制架构（占位骨架）

本目录按《串联腿机器人建模与控制开源文档》的分层实现，当前只建立文件与职责，接口与算法待逐个填充。

## 目录结构

```
application/chassis/
├── chassis.c / chassis.h            # 应用入口：ChassisInit() / ChassisTask(1kHz)，薄调度层
├── chassis_def.h                    # 公共枚举/结构体：模式、故障、十维状态、四维输入、参考、上下文
├── chassis_config.h                 # 整车参数：几何/质量/惯量/限幅/检测阈值（TODO: 按 CAD 填）
│
├── model/                           # 第 3~8 节：模型与增益（已实现，见 model/MODEL.md）
│   ├── leg_kinematics.c/.h          # 五连杆正逆解、雅可比 J、关节力矩↔工作空间力
│   ├── leg_geometry.c/.h            # l→l_b/l_w/I_leg 的 poly3；二维 poly33 曲面查询
│   ├── chassis_model.c/.h           # A_orig/B_u/B_x/B_offset 组装，A_L/B_L/U_d 腿长插值
│   ├── lqr_gain.c/.h                # LQR 增益 K(l) 查表与腿长插值
│   └── model_generated.h/.c         # PC 脚本生成的系数表（禁止手改）
│
├── sense_algorithm/                 # 第 10~11、14 节：状态估计与检测
│   ├── chassis_estimator.c/.h       # 组装十维状态、时间戳与有效性
│   ├── wheel_odometry.c/.h          # 轮速补偿、腿末端速度/加速度
│   ├── imu_attitude.c/.h            # Mahony、杆臂补偿、加速度投影
│   ├── speed_kf.c/.h                # [s_dot, a, b] 卡尔曼，触地/腾空观测切换
│   ├── support_force.c/.h           # 支持力估计
│   ├── contact_detect.c/.h          # 离地/触地检测
│   ├── fault_detect.c/.h            # 异常分级（Warn/Dangerous/Dead/OverTurn）
│   ├── step_detect.c/.h             # 台阶检测
│   ├── jump_window.c/.h             # 测距与起跳窗口
│   └── cross_bank.c/.h              # 过坎检测/动作叠加/退出
│
├── state_machine/                   # 第 13 节
│   ├── fsm_core.c/.h                # 三层状态机、事件生成、优先级仲裁、转移合法性
│   ├── fsm_power.c/.h               # Dead / Resurrection / Working
│   ├── fsm_mature.c/.h              # 稳态平衡 Init/Ctrl
│   ├── fsm_recovery.c/.h            # 倒地恢复
│   ├── fsm_jump.c/.h                # 主动跳跃
│   ├── fsm_flight.c/.h              # 被动腾空
│   └── fsm_step.c/.h                # Onestep/Twostep
│
├── balance_task/                    # 第 13~15 节：在线控制
│   ├── balance_control.c/.h         # LQR：U = -K[m⊙clamp(X-X_ref)] + U_d
│   ├── reference.c/.h               # 参考生成/斜坡/掩码/静态配平/航向收敛
│   ├── leg_length_ctrl.c/.h         # 腿长 PID（伸/收/过坎）+ 重力前馈
│   ├── swing_feedforward.c/.h       # 摆腿前馈：几何/门控/滤波/解析微分
│   ├── longitudinal.c/.h            # 速度轨迹规划与指令整形
│   ├── anti_flip.c/.h               # 防翻：侧翻临界、LTR、航向钳位、大摆角降权
│   └── output_map.c/.h              # 虚拟输入→轮/关节力矩，J^T、弹簧补偿、限幅
│
└── power/                           # 第 12 节
    ├── power_model.c/.h             # 6 项/12 项功率模型
    └── power_limit.c/.h             # 可用功率、能量约束、降额系数 λ
```

## 每 1 ms 的调用顺序

```
ChassisTask():
 1. SensorUpdate        # INS/DM-IMU、DM 反馈、轮速/电流、超电 E_remain、测距
 2. Estimator_Update    # 五连杆 → 虚拟腿；轮速补偿；KF；支持力
 3. Detect_Update       # 触地/异常/台阶/起跳窗/过坎
 4. FSM_Step            # 事件 → 仲裁 → 目标模式 → 转移/清理
 5. Power_Derate        # 在速度指令层算 λ
 6. Reference_Update    # 速度规划 → 摆腿前馈 → 静配平 → 腿长/摆角参考 → 掩码
 7. Model_Update        # 按当前腿长插值 K / A_L / B_L / U_d
 8. LQR_Update          # 四维虚拟输入
 9. Output_Map          # 腿长 PID、重力前馈、J^T、轮扭矩、弹簧补偿、限幅
10. MotorWrite          # DJIMotorSetTorque / DMMotorSetRef
11. Publish             # 反馈、UI、功率状态（可 100Hz 分频）
```

## 当前状态

- 所有子模块为**占位文件**：只包含文件头说明与空实现，尚未加入调用链；
- `chassis.c` 仍是旧逻辑，下一步先改成上述 11 步调度壳；
- `power/power_model.c/.h` 与 `power/power_limit.c/.h` 已按文档实现 6/12 项功率模型、可用功率和降额系数 λ；`chassis_power_control.c/h` 保留为 UI/消息兼容发布入口；
- `model_generated.h` 为空占位，需先建立 PC 端生成脚本。

## 实施顺序建议

1. Mature 通路：五连杆 → 估计 → KF → LQR → 腿长 PID → 轮扭矩
2. 检测层：触地/异常；随后 Recovery
3. 功率降额（速度层 λ）
4. 摆腿前馈、静态配平、防翻
5. Jump/Flight/Step/Bank（依赖测距与状态机）
