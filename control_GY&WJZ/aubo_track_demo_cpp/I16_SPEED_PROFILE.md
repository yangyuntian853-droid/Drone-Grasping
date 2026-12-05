# i16 仿真速度配置（2026-12-05）

当前采用官方新版 i16 规格中的最大角速度：J1/J2 178°/s，J3 267°/s，
J4/J5/J6 237°/s；弧度值为 [3.106686069,3.106686069,4.660029103,
4.136430327,4.136430327,4.136430327] rad/s。

来源：https://developer.aubo-robotics.cn/hardware/user_manual/robot_arm_i_user_manual.html

旧版 i16 CB-M 手册的 J4/J5/J6 为 178°/s；本项目几何仍来自历史 i16 URDF，
本次仅更新仿真速度配置，不代表已确认某台实机的硬件版本与全部动态能力。

公开规格没有明确这六个轴固定的最大加速度值。官方 SDK 提供
RobotConfig.getJointMaxAccelerations()、getJointMaxSpeeds() 从控制器查询：
https://www.aubo-robotics.cn/assets/aubo/download/ARCS/SDK/aubo_sdk_api_docs_V1.0.0_20230704.pdf

本次使用六轴 10 rad/s² 作为仿真参考加速度上限（原项目 MoveIt 已使用此值），
不是官方最大加速度。此前控制节点统一采用 0.7 rad/s、1.5 rad/s²；
现在按六轴数组独立限幅，速度/加速度缩放均默认 1.0。URDF、MoveIt YAML、
C++ 共用限位和分级节点已同步更新，关节位置范围及惯量未改。
限制的是控制参考增量，不构成物理实际速度/加速度的严格动态证明。

启动方式：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/aubo_ws
source install/setup.bash
ros2 launch aubo_track_demo grading_track_cpp.launch.py speed_scale:=1.0 acceleration_scale:=1.0
```

缩放范围 (0,1]，例如 speed_scale:=0.5 acceleration_scale:=0.5。
六轴参数为 joint_velocity_limits、joint_acceleration_limits，顺序为
shoulder、upperArm、foreArm、wrist1、wrist2、wrist3，节点对数组长度和数值做检查。
仿真实时因子仍为 0.25，因此 GUI 中动作的实际时间约为仿真时间的四倍；
本次没有通过加快仿真时钟来改变运动速度，以保留 RGB-D 渲染余量。
变更前备份：~/aubo_ws/speed_backup_20261205。

验证：4 个相关包构建成功，6 个 C++ 用例通过（colcon 含包装项报告 7 项）。
12 s 仿真接受 368 帧，首次进入 FOLLOW 为控制启动后 2.216 s，
旧限速那次记录为 7.576 s。两次非固定观测回放，仅说明本次接近过程明显加快。
本次精级/伸出阶段到预测表面点的距离中位数仍为 51.75 mm，
提高关节上限没有消除动态跟踪滞后，不能当作带宽或定位精度提升的证明。
