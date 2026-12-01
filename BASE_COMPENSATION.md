# 船载 AUBO 机械臂基座运动补偿

当前主方案为 IMU 与高度观测融合、岭回归 VAR 短时预测、阻尼雅可比反馈及速度前馈。默认模型为 AUBO i16，支持 i12。

## 运行环境

Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、gz_ros2_control、NumPy、PyKDL。MPC 实验另需 SciPy 和 OSQP，依赖见 `aubo_sim/requirements-mpc.txt`。

将 `aubo_sim` 放入 ROS 工作区的 `src` 下并构建。

```bash
source /opt/ros/jazzy/setup.bash
cd ~/aubo_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select aubo_sim --symlink-install
source install/setup.bash
ros2 launch aubo_sim aubo_gazebo.launch.py wave:=true compensate:=true
```

强浪实验示例。

```bash
ros2 launch aubo_sim aubo_gazebo.launch.py wave:=true compensate:=true \
  wave_mode:=multisine heave:=0.242 roll:=0.194 pitch:=0.192 period:=6.0 \
  sensor_delay_ms:=30 cmd_delay_ms:=10 hold_sec:=0 engage_sec:=5 \
  control_method:=jacobian predict_method:=ridge
```

海浪按固定幅度参数持续运行。机械臂先平滑移动到准备姿态，再用五秒逐渐接入完整补偿。五秒从补偿开始计时，就位和初始化时间另计。参数是叠加波形幅度上界，实际峰值取决于波形和采样区间。

## 内容

- `aubo_sim/scripts` 包含海浪、传感器融合、预测与补偿节点及验证脚本。
- `aubo_sim/urdf` 与 `meshes` 包含机械臂和平台模型。
- `aubo_sim/launch`、`config`、`world` 提供仿真启动和控制器配置。
- `aubo_sim/models` 与 `data` 提供残差神经网络实验权重、训练记录。
- `aubo_sim/docs` 保存部分仿真对照数据。
- `platform_control` 提供 MOTUS 六轴平台脚本生成、UDP 编解码和本机回环测试。厂家手册、软件安装包和本机快捷方式单独保管。
- `tools/aubo_stop_reset.py` 提供 AUBO SDK 停机状态诊断，密码在运行时交互输入。

详细说明见 `aubo_sim/README-运动补偿.md`、`README-MPC.md`、`README-神经网络残差.md`。MPC 和神经网络作为可选实验方案保留，当前默认仍为岭回归与雅可比控制。

六轴平台程序的默认动作是生成或检查轨迹。实体设备联调需要核对平台参数、协议和现场状态。手册所列 TZ 范围为 ±80 mm，不能直接使用仿真中的单边 20 cm 指令。
