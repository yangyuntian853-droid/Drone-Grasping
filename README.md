# Drone-Grasping · 固定翼无人机动态吸附回收

面向船载回收场景，本项目研究如何用 AUBO i16 六轴机械臂和腕部 RealSense D405，在无人机与机械臂基座都可能运动的条件下，跟踪固定翼无人机的局部翼面，预测可接近时机，通过真空吸盘完成接触、密封和保持。现阶段使用摆动配重验证仿真闭环，用固定板和移动板开展台架联调，并在独立的 Gazebo 场景中验证基座运动补偿。

## 预期成果

- **动态回收原型**。将 RGB-D 观测、手眼标定和目标运动预测接入机械臂闭环。机械臂先在翼面外悬停并匹配相对运动，再沿翼面法向接近，利用负压反馈确认密封并验证载荷保持。
- **船载基座运动补偿**。估计并短时预测平台的升沉、横摇和纵摇，减小基座扰动引起的末端位姿误差，并与目标跟踪共用坐标系和时间基准。
- **可复现的验证记录**。按仿真、固定板与移动板台架、六轴平台集成和实翼试验逐级验证。记录预测误差、末端跟随误差、接触速度、吸附成功率和保持时间。

## 当前进展

截至 2026-12-18，公开仓库的代码和实验记录分布在以下四个开发分支。此页是 `main` 的项目入口。

| 分支 | 已实现或已有记录 | 文档入口 |
| --- | --- | --- |
| `vision` | MuJoCo 中已实现 AUBO i16 对摆动配重的三维识别、跟踪、软接近和模拟吸附。实机视觉模块包含 D405 深度对齐、AprilTag 位姿估计、手眼标定、移动板估速和悬停点预测。 | [MuJoCo 仿真](https://github.com/yangyuntian853-droid/Drone-Grasping/blob/vision/README.md) · [D405 实机视觉](https://github.com/yangyuntian853-droid/Drone-Grasping/blob/vision/d405_hardware_vision/README.md) |
| `aubo_control` | 已实现固定板 MoveLine 抓取、ServoJ 跟随和移动板抓取流程，包含阀控输出读回、逆解连续性和反馈过期检查。另有独立的 C++17 跟踪控制工程，其验证记录包含 6 项离线测试。 | [Python 台架控制](https://github.com/yangyuntian853-droid/Drone-Grasping/blob/aubo_control/d405_pick_control/README.md) · [C++ 验证记录](https://github.com/yangyuntian853-droid/Drone-Grasping/blob/aubo_control/aubo_real_control/VALIDATION.txt) |
| `software` | 集成 D405 画面、AUBO 关节与 TCP 状态、阀控状态、路线预检和控制模式切换。12 月 17 日更新后，监控台默认运行「预测拦截＋实时跟随」，以约 80 mm 法向间隙为目标，阀门保持关闭。 | [运行与联调说明](https://github.com/yangyuntian853-droid/Drone-Grasping/blob/software/README.md) |
| `base_compensation` | 在 ROS 2 / Gazebo 中实现 IMU 与模拟高度观测融合、岭回归 VAR 短时预测，以及阻尼雅可比反馈和速度前馈。保留 MPC 和神经网络残差对照实验。MOTUS 六轴平台已有轨迹生成、UDP 编解码和本机回环测试。 | [基座补偿](https://github.com/yangyuntian853-droid/Drone-Grasping/blob/base_compensation/BASE_COMPENSATION.md) · [MOTUS 平台工具](https://github.com/yangyuntian853-droid/Drone-Grasping/blob/base_compensation/platform_control/README.md) |

### 已记录的验证结果

- **动态接近仿真。** 在 27 组、每组 12 秒的 MuJoCo 同条件对照中，软接近将吸附前碰撞的峰值法向闭合速度从 2.13 m/s 降至 0.184 m/s。窗口内完成并保持模拟吸附的组数从 27/27 降至 19/27。 [仿真对照记录](https://github.com/yangyuntian853-droid/Drone-Grasping/blob/vision/README.md#软接近与碰撞验证2026-12-01)
- **基座补偿仿真。** 在文档所列的三频波和不规则波复测中，默认雅可比方案的末端位置 RMSE 分别为 2.60 mm 和 1.29 mm。 [Gazebo 对照记录](https://github.com/yangyuntian853-droid/Drone-Grasping/blob/base_compensation/aubo_sim/README-MPC.md#闭环复测结果)

目前的验证覆盖软件仿真、离线测试和使用标记板的台架联调。下一阶段将联调实体六轴平台与机械臂，验证基座补偿和移动目标跟踪同时运行时的表现，并补齐实测负压、载荷保持及实翼接触数据。船载条件下对飞行中固定翼无人机的端到端吸附回收仍待验证。
