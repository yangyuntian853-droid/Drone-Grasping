# 岭回归预测与 MPC 基座运动补偿

当前 launch 默认使用 `predict_method:=ridge control_method:=jacobian`。MPC 实验通过 `control_method:=mpc` 启用，采用 IMU 融合状态和岭回归预测序列，每次滚动优化未来 200 ms 的关节运动。

## 启动与对照

```bash
source /opt/ros/jazzy/setup.bash
source ~/aubo_ws/install/setup.bash
ros2 launch aubo_sim aubo_gazebo.launch.py wave:=true compensate:=true \
  wave_mode:=multisine heave:=0.242 roll:=0.194 pitch:=0.192 period:=6.0 \
  sensor_delay_ms:=30 cmd_delay_ms:=10 control_method:=mpc predict_method:=ridge
```

使用 `control_method:=jacobian` 可运行原有雅可比反馈与前馈控制。MPC 模式要求 `use_prediction:=true predict_method:=ridge`。依赖 SciPy 和 OSQP 1.1.3，当前 WSL 已安装，其他环境可根据 `requirements-mpc.txt` 安装 OSQP。

## 优化模型

在当前机械臂状态附近固定雅可比 J，使用速度输入 u，预测关节位置和末端位姿增量。

```
q[i+1] = q[i] + Δt u[i]
Δx[i+1] ≈ J (q[i+1] - q[0])
e_ref[i+1] = diff(T_current, inverse(T_base_predicted[i+1]) T_world_target)
```

初始关节位置根据测量时间戳、指令延迟和控制器调度时间外推。平台预测步长同时包含状态测量年龄，指令延迟和调度时间。通过相邻未来目标求速度，并映射为关节速度参考 u_ref。

最小化下面的二次目标。

```
1/2 Σ ||J(q[i+1]-q[0]) - e_ref[i+1]||²_Q
  + 1/2 Σ ||u[i] - u_ref[i]||²_R
  + 1/2 Σ ||u[i] - u[i-1]||²_S
```

默认 Q=diag(100,100,100,100,100,100)，R=0.5 I，S=0.01 I。位置误差单位为 m，旋转误差为 rad，这组权重针对当前仿真调试。每步使用局部姿态旋转向量近似。

约束包括 URDF 关节位置范围、URDF 最大关节速度，以及用户设定的最大关节加速度。

```
q_min ≤ q[i] ≤ q_max
-v_max ≤ u[i] ≤ v_max
|u[0] - v_measured| ≤ a_max / control_rate
|u[i] - u[i-1]| ≤ a_max Δt
```

默认 `mpc_steps:=10`、`mpc_step_sec:=0.02`、`mpc_acceleration:=10.0`，即 10 步、200 ms 时域和 10 rad/s² 加速度限制。加速度是本次设定的仿真参数，URDF 没有提供厂家加速度限制。

每个控制周期执行优化结果的第一个速度，通过已辨识的 Gazebo 位置伺服响应系数转换成位置指令。约束针对优化模型，实际关节运动仍受离散伺服响应和模型误差影响。当前模型使用局部运动学，尚未包含关节力矩、船体水动力和抓取接触动力学。

## 求解与监测

使用 OSQP 热启动求解，绝对和相对容差均为 1e-5，最大迭代 1500，求解时间上限 6 ms。解的数值残差和状态通过检查后才应用。求解失败时回退到原有雅可比反馈前馈控制，保留关节位置、速度限制，并记录回退标记。回退控制不提供 MPC 的加速度约束。

`/compensation/mpc` 的 Float64MultiArray 依次输出总计算耗时(ms)、原始残差、对偶残差、迭代次数、回退标记。OSQP 的时限针对其内部求解，Python 构造目标和更新矩阵也会占用控制周期。

数值回归检查包含无约束解析最优解对照，以及速度、加速度和关节位置约束激活场景。

```bash
python3 ~/aubo_ws/src/aubo_sim/scripts/check_mpc.py
```

## 闭环复测结果

统计 i16 的模拟时间 16–40 秒，传感器延迟 30 ms，指令延迟 10 ms，每组约 2400 个误差样本。两种控制器均使用岭回归预测。

| 工况 | 雅可比控制位置 RMSE | MPC 位置 RMSE | MPC 峰值位置误差 | MPC 姿态 RMSE |
|---|---:|---:|---:|---:|
| 三频波，实测峰值约 20 cm / 10° | 2.60 mm | 4.28 mm | 10.28 mm | 0.135° |
| 不规则波，种子 71，参考周期 5.7 s | 1.29 mm | 1.64 mm | 3.50 mm | 0.044° |

MPC 总计算耗时的 95 分位分别约 1.42 / 1.46 ms。两个统计窗口内求解回退比例均为 0，仿真实时因子约为 0.99。当前参数下，雅可比控制在这两组测试中的位置误差更低。MPC 已实现未来轨迹与模型内约束的滚动优化，精度提升需要进一步的模型和参数辨识。

测试结果保存在 `docs/mpc_metrics/`。其中原控制器数据来自同样种子、周期和模拟时间区间的基线记录。MPC 的加速度边界属于预测模型约束，不能由这些末端误差统计推断为实际硬件的安全保证。开始补偿时的启动过渡段未计入表中。

OSQP 求解器与设置参考 [Python 接口文档](https://osqp.org/docs/interfaces/python.html)。
