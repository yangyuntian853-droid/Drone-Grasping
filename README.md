# Drone-Grasping：机械臂控制分支

本分支 `aubo_control` 保存机械臂控制侧工作；视觉研究代码在 `vision` 分支。

## 2026-12-17 更新静抓动控制

- [实机抓取控制](d405_pick_control/README.md)新增「预测拦截＋实时跟随」模式，保持约 80 mm 悬停间隙，禁止写入 IO。原有移动板抓取仍是独立入口。
- 仅跟随模式在预对位和实时跟随中按关节余量调整平移前看量。保留 J4 换向平滑、逆解连续性和反馈过期保护。
- [完整监控台](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/software)和[实机视觉](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/vision/d405_hardware_vision)已同步更新。

## 2026-12-09 新增 D405 实机抓取控制

- 新增 [`d405_pick_control/`](d405_pick_control/README.md)，归档腕部 D405 和 AUBO i16 联调使用的 Python 控制代码，涵盖固定板 MoveLine 抓取、固定板 GitHub ServoJ 跟随与移动板 ServoJ 跟随。
- 固定板模式支持从远处经中继观察位接近，到位复拍后再检查精抓起点。吸取阶段控制 DO00、DO01 并读回两路状态，固定板抓取后沿复核路线回位。
- 同目录收录控制柜反馈、SDK/RPC 接口、AuboSim 演示构建及离线测试。网页入口和实机配置见 [`software` 分支 README](https://github.com/yangyuntian853-droid/Drone-Grasping/blob/software/README.md)。

## 2026-12-05 C++ 实机控制和跟踪诊断

- [独立实机控制工程](aubo_real_control/README.md)：面向桌面 AUBO SDK 0.17.1 的 C++17 工程，提供只读 inspect 和持续 track 入口；不再依赖仿真场景或预录轨迹。
- [最新 −Y 面跟踪与速度同步](control_GY&WJZ/aubo_track_demo_cpp/SURFACE_SYNC.md)：Gazebo RGB-D 输入、双阈值分级、连续伺服及速度同步判据。
- [滞后诊断报告](control_GY&WJZ/diagnostics/20261205/DIAGNOSIS.txt)：三组 20 秒仿真、原始 CSV、逐组指标和 C++ 离线分析程序。
- [i16 速度参数依据](control_GY&WJZ/aubo_track_demo_cpp/I16_SPEED_PROFILE.md)：新版规格与历史型号的差异、仿真加速度设定。

### C++ 实机工程与仿真验证

实机控制核心 6 项离线测试通过，后端对本地 SDK 头文件语法检查通过；尚未完成 MSVC 链接、相机采集接入或实体机器人验证。SDK 二进制、真实账号、口令和现场配置不入库。TCP、手眼标定、控制器 IP、固件/ARCS 版本需要现场确认。

当前仿真已短时达到速度同步，但尚未稳定同时达到位置与速度同步；不能当作最终吸取精度或防撞安全已验收。三组诊断显示提频和单独提高参考加速度没有明显改善误差，速度估计仍有约 166 ms 的等效相位滞后。原始 `aubo_src` 历史快照保留，跟踪与诊断代码位于 `control_GY&WJZ`。

## 仿真启动

将 `control_GY&WJZ` 下四个包复制到 ROS 2 Jazzy 工作区的 `src`，安装依赖后：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select aubo_description aubo_moveit_config aubo_track_demo aubo_track_demo_cpp
source install/setup.bash
ros2 launch aubo_track_demo grading_track_cpp.launch.py duration:=60.0
```

实机构建、网络准备、实时视觉输入协议和运行入口见独立工程 README。默认控制参数保持 fine_rate=60、diagnostic_acceleration_multiplier=1；放宽加速度的开关仅用于隔离仿真诊断。
