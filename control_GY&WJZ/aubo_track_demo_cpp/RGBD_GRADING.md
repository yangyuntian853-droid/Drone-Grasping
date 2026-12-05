# C++ RGB-D 与双阈值粗精分级控制

原启动命令保持可用：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/aubo_ws
colcon build --symlink-install --packages-select aubo_track_demo_cpp aubo_track_demo
source install/setup.bash
ros2 launch aubo_track_demo grading_track_cpp.launch.py
```

无窗口也需要渲染相机，可使用：

```bash
ros2 launch aubo_track_demo grading_track_cpp.launch.py \
  gz_args:="$(ros2 pkg prefix aubo_track_demo)/share/aubo_track_demo/models/grading_rgbd.sdf -r -s --headless-rendering"
```

## 链路与移植范围

Gazebo RGB-D 渲染 → ROS 图像桥接 → C++ 红色目标分割 → 米制深度反投影 →
RANSAC 主平面与矩形拟合 → 目标中心及协方差 → 采集时刻 CV-KF → 延迟补偿 →
双阈值状态机 → 异步 MoveIt IK → 关节轨迹控制器。

借鉴 vision 项目中的深度平面拟合、尺寸先验、歧义拒绝、采集时间坐标变换、
锁定确认和不确定度判据，针对本项目的 60 mm 红色方块实现 C++ 版本。
不是整个 MuJoCo 项目的逐行翻译：未移植球摆 EKF、微振频率分解、腕部换视角、
AprilTag、无颜色先验的纯深度分割或模拟真空密封。

原 swing_vision.py 独立生成解析轨迹，未读取图像，且从节点启动时起算摆动相位；
新启动入口不再运行它。新视觉节点和控制节点都不读取实体真值或摆动参数。
amp_deg 只用于临时生成物理目标 SDF，与图像中实际可见的运动一致。
算法节点、滤波器、状态机、拟合和测试均为 C++17；已有 Python launch 只负责 ROS 编排。

## 双阈值定义

- d：实际法兰位置到“预测目标朝机械臂一侧表面点”的三维距离。
  原代码使用中心距离，半边长与 r0 的组合会使伸出门限不可达。
- APPROACH → FOLLOW：d ≤ r 且 2σ ≤ delta1，连续 n_confirm 个控制周期成立。
- FOLLOW → APPROACH：d ≥ R 或 2σ > delta2，连续确认。r 与 R 之间保持原模式。
- FOLLOW → EXTEND：d ≤ r0 且不确定度合格。
- EXTEND → FOLLOW：d ≥ 2*r0、质量超限或超时。
- 任意阶段观测/关节反馈过期 → OBSERVE，发送保持轨迹；新观测至少确认六帧后恢复。

R 默认按观测实际年龄、估计速度与伺服时间自适应，并夹紧缓冲带宽。
粗段实际以 15 Hz 请求 IK/发布，精段和伸出段为 30 Hz 仿真时间频率。
预测协方差随观测年龄增长，每帧重新融合协方差；拒绝乱序、非有限值和创新异常。
FK 由同一 URDF 在本地 KDL 计算；IK 异步并丢弃超时/过期结果，避免默认互斥回调组死锁。
轨迹参考增量受关节速度和加速度约束；这不等同于实际关节的严格动态限幅证明。

## 相机与模型假设

固定相机位于 (0.20,-0.60,0.50)，RPY=(0,0,0.994837674)，
世界系与 base_link 在此场景重合。修改相机时必须同时更新世界文件与节点外参。
320×240 图像、30 Hz 传感器目标频率；WSL 世界实时因子默认 0.25，
给实际渲染留下余量。实际帧率由硬件决定。
RGB/深度按完全相同的采集时间匹配，有界缓存；模拟 100 ms 传输延迟但保留采集时间戳。
红色连通区域须有完整的已知 60 mm 方形平面支持，多个合格目标时拒绝输出。
姿态协方差标为未知，控制器沿标定的 -X 方向接近，未实现任意物体姿态抓取。
失去目标时保持当前位置，未实现有碰撞约束的主动退离和换视角搜索。

末端仍是 wrist3_Link 法兰，最终预留 10 mm 间距；EXTEND 是接近模式，
没有夹爪/吸盘实体、负压反馈、抓取附着或搬运成功判据。
MoveIt 的 avoid_collisions 检查规划场景；深度图尚未作为 OctoMap 场景输入。

## 验证与诊断

```bash
colcon test --packages-select aubo_track_demo_cpp --event-handlers console_direct+
colcon test-result --verbose
ros2 topic echo /vision/status
ros2 topic echo /approach/state
```

启动入口的质量门限默认 delta1=0.025、delta2=0.045 m，适配实际图像及 100 ms
延迟下的预测协方差；当前距离门限为 r=0.100、R=0.150、r0=0.030 m（2026-12-05 扩大精跟踪范围）。

CSV：/tmp/grading_track.csv，包含状态、表面距离、2σ、R、观测年龄、锁定、
实际末端、预测目标及 IK 可用性。启动参数支持 r、R、r0、amp_deg、duration。
测试覆盖延迟补偿、异常/乱序观测、预测协方差增长、失效、双阈值滞回及完整/残缺深度平面。
原文件备份位于 ~/aubo_ws/grading_backup_20261205，含 COLCON_IGNORE。

## 本机验证记录（2026-12-05）

Release 构建成功，6 个 C++ 用例通过，包含雅可比接近奇异时的前馈数值稳定性。
20 s 仿真出现 OBSERVE、APPROACH、FOLLOW、EXTEND 全部模式，并实际触发质量退回与
过期保持。一次无速度前馈的运行接受 577 帧观测；已锁定 FOLLOW/EXTEND 样本中，
末端到预测表面点的距离最小 9.81 mm，中位数 50.48 mm，P95 为 87.65 mm。
该距离不是独立真值误差，也不是相对于 10 mm 停距目标的定位误差。
这是场景内链路验证，不能据此声称达到抓取精度或优于旧版；尚无同观测回放的完整对照。

另一次启用阻尼雅可比速度前馈的运行中位距离为 56.67 mm、P95 为 88.50 mm，
没有显示改善。因此 velocity_feedforward 默认 0，保留为需重新整定的实验参数；
本次两次运行并非严格固定观测的消融对照，不能据此定论前馈方法无效。
当前位置轨迹控制仍有厘米级跟踪滞后，应进一步联调伺服响应后再加入真实吸附执行。

最终默认配置另做 2 s 控制时段的启动检查，接受 76 帧并正常打印 Finished。
验证脚本超时后以 SIGINT 结束整个仿真；现有 MoveIt move_group 在退出析构时记录
了 -11 崩溃，运行阶段未见同类错误，该外部组件退出问题尚未修复。

Gazebo 相机桥接采用官方的 [RGB-D 消息桥接方式](https://github.com/gazebosim/ros_gz/blob/ros2/ros_gz_sim_demos/config/rgbd_camera_bridge.yaml)。

当前 C++ 尚未移植 vision 的 synchronized/approach_gap/contact_guard：没有按法向闭合速度和制动距离限制末端速度，不能继承 MuJoCo 软接近的防撞实验结论。
