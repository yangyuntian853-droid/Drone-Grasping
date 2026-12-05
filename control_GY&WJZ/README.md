> 最新进展：当前 C++ 分级入口已升级为实际 RGB-D、−Y 面跟踪与速度同步；与旧 Python 演示不再功能一致。以 [SURFACE_SYNC.md](aubo_track_demo_cpp/SURFACE_SYNC.md) 为准。实机工程位于 [../aubo_real_control](../aubo_real_control/README.md)。

# control_GY&WJZ —— AUBO i16 运动目标跟踪与控制

本目录收录本项目**控制侧**的全部代码：三个可在 Gazebo 中运行的演示，
以及面向 AUBO 实机（arcs SDK）的适配基础。

配套的视觉估计代码在仓库根目录的 `capture_sim/`（由队友维护），
本目录只负责"拿到目标位置之后怎么动"。

---

## 一、包含哪些包

```
control_GY&WJZ/
├── aubo_description/          机器人 URDF、网格、控制器配置
├── aubo_moveit_config/        SRDF、逆解插件配置、关节限位
├── aubo_track_demo/           三个演示的 launch、模型、Gazebo 插件、视觉节点（Python）
└── aubo_track_demo_cpp/       三个演示的控制节点（C++）+ Gazebo 插件
```

| 包 | 语言 | 作用 |
|---|---|---|
| `aubo_description` | XML | 机器人模型，gazebo 插件挂在这里 |
| `aubo_moveit_config` | YAML/SRDF | MoveIt 配置，提供 `/compute_ik`、`/compute_fk` |
| `aubo_track_demo` | Python | launch 组织、SDF 模型、摆动视觉源 |
| `aubo_track_demo_cpp` | C++ | 三个演示的控制逻辑、Gazebo 位姿驱动插件 |

> Python 与 C++ 两套控制节点**功能一一对应**，可任选其一运行。
> 上实机建议用 C++（arcs SDK 是 C++ 库）。

---

## 二、三个演示

| 演示 | launch | 做什么 |
|---|---|---|
| **三维定点** | `cartesian_ptp_cpp.launch.py` | 给 5 个不共面的点，逐点逆解→运动→正解核对→残差补正 |
| **摆动表面跟随** | `swing_track_cpp.launch.py` | 末端贴着摆动物体"垂直于摆平面"的那一面走，间隔 2 cm |
| **粗精分级跟踪** | `grading_track_cpp.launch.py` | 视觉闭环 + 三段状态机（粗跟踪/精跟踪/伸出）+ 双阈值滞回 |

对应的 Python 版去掉 `_cpp` 后缀即可（如 `cartesian_ptp.launch.py`）。

---

## 三、环境要求

已在 **Ubuntu 24.04 + ROS 2 Jazzy** 上验证：

```bash
sudo apt install \
  ros-jazzy-desktop \
  ros-jazzy-moveit \
  ros-jazzy-moveit-kinematics \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-controller-manager \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-robot-state-publisher

# Gazebo Harmonic（ros-jazzy-ros-gz 会带进来），确认版本
gz sim --versions
```

Python 依赖（视觉源节点用）：`numpy`

---

## 四、编译

```bash
mkdir -p ~/aubo_ws && cd ~/aubo_ws
# 把本目录放到 src/ 下（或直接把本目录当 src 用）
ln -s "$(pwd)/control_GY&WJZ" src   # 视你的目录结构而定

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

**Gazebo 插件已由 CMake 自动编译**（`aubo_track_demo_cpp` 的 `swing_pose_driver`
目标，装到 `lib/libswing_pose_driver.so`），不需要再手工跑 build.sh。

---

## 五、运行

```bash
source /opt/ros/jazzy/setup.bash
source ~/aubo_ws/install/setup.bash

# ① 三维定点（最简单，验证环境是否正常）
ros2 launch aubo_track_demo cartesian_ptp_cpp.launch.py

# ② 摆动表面跟随
ros2 launch aubo_track_demo swing_track_cpp.launch.py

# ③ 粗精分级（专利实施例三，会写 CSV）
ros2 launch aubo_track_demo grading_track_cpp.launch.py
```

**无界面机器**（WSL / 服务器）追加：

```bash
ros2 launch aubo_track_demo cartesian_ptp_cpp.launch.py gz_args:="$(ros2 pkg prefix aubo_track_demo)/share/aubo_track_demo/models/aubo_fast.sdf -r -s"
```

即把 `gz_args` 里的世界文件换成 `aubo_fast.sdf`（4 ms 步长，比默认快 4 倍）并加 `-s`（无 GUI）。

---

## 六、验证是否正常

| 演示 | 期望输出 |
|---|---|
| 三维定点 | 每点分两次收敛，最终误差 0.3–1.5 mm |
| 摆动表面跟随 | 控制环 ~18 Hz，稳态误差 ~50 mm |
| 粗精分级 | 18 s 内 10 次左右 `FOLLOW -> APPROACH` 迁移，CSV 写到 `/tmp/grading_track.csv` |

---

## 七、目录说明（读代码的顺序）

```
aubo_track_demo_cpp/src/
├── cartesian_ptp_node.cpp     ① 最短：逆解 → 运动 → 核对 → 补正
├── pendulum_track_node.cpp    ② 预解 → 查表 → 30 Hz 流式下发
├── grading_track_node.cpp     ③ 视觉闭环 + 状态机（专利核心）
└── swing_pose_driver.cc       Gazebo 插件：物理步里直接驱动摆动目标
```

三个节点共用的常量与工具在 `include/aubo_track_demo_cpp/common.hpp`
（关节名、速度/加速度限值、工具朝向四元数、最短时间计算、smoothstep）。

---

## 八、上实机

见仓库内的 `上实机适配说明.md`，要点：

- 决策逻辑（状态机、阈值、逆解）可直接复用
- 执行层要换：`/joint_trajectory_controller` → arcs SDK 的 `servoJoint()` / `moveJoint()`；
  `/joint_states` → `getRobotState()->getJointPositions()`
- 需要 Linux 版 arcs SDK（当前仓库未包含）

---

## 九、已知限制

- 所有演示**只在 Gazebo 中验证过**，未接实机
- `pendulum_track` 是开环查表（按预设摆动模型预解），不是真视觉闭环；
  真视觉闭环请用 `grading_track`
- 关节限位按 ±360° 配置（官网值），实机需自行收窄
- 加速度 10 rad/s² 是工程估计值，非官方数据
