# AUBO i16 仿真框架（ROS2 Jazzy + Gazebo Harmonic + MoveIt2）

AUBO i16 六自由度机械臂的 Gazebo 仿真 + MoveIt 运动规划框架，供组员共享、二次开发。

- `aubo_description/`：机器人"身体"描述包 —— URDF 模型、网格、控制器配置
- `aubo_moveit_config/`：机器人"大脑"配置包 —— SRDF 语义、运动学、关节限位、启动文件

---

## 目录总览

```
aubo_src/
├── README.md                      本文件
├── aubo_description/              机器人模型描述包（官方包，BSD 协议）
│   ├── CMakeLists.txt             构建/安装规则
│   ├── package.xml                包元信息
│   ├── .gitignore                 git 忽略规则
│   ├── CHANGELOG.md               官方包变更日志
│   ├── README.md                  官方包说明
│   ├── config/
│   │   └── aubo_controllers.yaml  控制器配置（核心，仿真必用）
│   ├── launch/
│   │   ├── aubo_viewer.launch.py  RViz 可视化启动（官方遗留，本项目不用）
│   │   └── load_aubo.launch       ROS1 时代加载 URDF（遗留）
│   ├── meshes/aubo_i16/           网格文件（i16 唯一保留的机型）
│   │   ├── collision/link0~6.STL  碰撞模型
│   │   └── visual/link0~6.DAE/.3ds 显示模型
│   ├── rviz/
│   │   └── view_robot.rviz        RViz 界面配置
│   ├── scripts/
│   │   ├── calibrate_urdf_dh.py   DH 参数校准脚本
│   │   └── move_demo.py           定点到定点（PTP）演示节点
│   ├── urdf/
│   │   ├── aubo_i16.urdf          纯 URDF（仅模型，无控制插件）
│   │   ├── aubo_i16_control.urdf  带 ros2_control + Gazebo 插件（仿真实际用这个）
│   │   └── aubo_i16.srdf          语义描述（官方遗留，本项目用 moveit 包里的）
│   ├── xacro.sh                    构建时把 urdf 转 xacro（CMake 自动调用）
│   └── ros1_xacro.sh               ROS1 版同上（ROS2 下不用）
└── aubo_moveit_config/            MoveIt 配置包（自建）
    ├── CMakeLists.txt             构建/安装规则
    ├── package.xml                包元信息
    ├── config/
    │   ├── aubo_i16.srdf          语义描述（规划组、预设位姿、碰撞禁用）★实际生效
    │   ├── joint_limits.yaml      关节速度/加速度限位
    │   ├── kinematics.yaml        逆运动学（IK）求解器配置
    │   ├── moveit_controllers.yaml MoveIt 与 ros2_control 控制器对接
    │   └── pilz_cartesian_limits.yaml  Pilz PTP 笛卡尔限位（可选）
    └── launch/
        ├── bringup.launch.py      仿真"身体"启动：Gazebo + 生成机器人 + 激活控制器
        └── demo.launch.py         运动规划"大脑"启动：move_group
```

---

## 一、aubo_description —— 机器人模型描述包

### 包级文件

| 文件 | 作用 |
| --- | --- |
| `package.xml` | ROS2 包元信息：包名、版本 1.3.3、作者（AUBO 官方）、BSD 协议、依赖。 |
| `CMakeLists.txt` | 构建脚本。核心作用是把 `launch / config / meshes / urdf / rviz` 五个目录安装到 `install/share/aubo_description/`，让 `package://aubo_description/...` 能解析到；同时把 `calibrate_urdf_dh.py` 装成可执行脚本。构建时还会自动跑一次 `xacro.sh`。 |
| `.gitignore` | 告诉 git 忽略 `.vscode/`、`__pycache__` 等临时文件。 |
| `CHANGELOG.md` / `README.md` | 官方包自带的变更日志和说明文档，随官方包一起分发，本项目未改动。 |

### 模型文件（URDF / SRDF）

机器人共 **6 个旋转关节（6 自由度）**、**8 个 link**、**7 个关节（6 旋转 + 1 固定）**。

| 文件 | 作用 |
| --- | --- |
| `urdf/aubo_i16.urdf` | **纯几何模型**：只有 link（惯性/外观/碰撞）、joint（6 旋转关节 + world_joint 固定关节）和 DH 参数，**不含任何控制插件**。用于单纯看模型、算运动学。 |
| `urdf/aubo_i16_control.urdf` | **仿真实际用的模型**：在 `aubo_i16.urdf` 基础上追加两段 —— ① `<ros2_control>` 声明每个关节的 position 命令/状态接口，用 `gz_ros2_control/GazeboSimSystem` 硬件插件；② `<gazebo>` 段挂 `gz_ros2_control-system` 插件并指向控制器配置文件。`bringup.launch.py` 和 `demo.launch.py` 加载的都是这个文件。 |
| `urdf/aubo_i16.srdf` | 官方包自带的语义描述（定义 `manipulator_i16` 规划组、虚拟关节、相邻 link 碰撞禁用）。**本项目实际不用它**，MoveIt 用的是下面 `aubo_moveit_config/config/aubo_i16.srdf`；这份只是随官方包保留。 |

> 两个 URDF 的唯一区别：`aubo_i16_control.urdf` 末尾多了 `<ros2_control>` 和 `<gazebo>` 两段。想改几何/关节就用 `aubo_i16.urdf`，想改仿真控制就动 `aubo_i16_control.urdf`。

**link / joint 命名对应关系**（`aubo_i16_control.urdf` 内部）：

| link | 前一个 joint | 说明 |
| --- | --- | --- |
| `world` | — | 世界坐标系（外部固定参考） |
| `base_link` | `world_joint`（固定） | 底座 |
| `shoulder_Link` | `shoulder_joint` | 肩 |
| `upperArm_Link` | `upperArm_joint` | 大臂 |
| `foreArm_Link` | `foreArm_joint` | 小臂 |
| `wrist1_Link` | `wrist1_joint` | 腕 1 |
| `wrist2_Link` | `wrist2_joint` | 腕 2 |
| `wrist3_Link` | `wrist3_joint` | 腕 3（末端，法兰） |

6 个旋转关节即 `shoulder_joint → upperArm_joint → foreArm_joint → wrist1_joint → wrist2_joint → wrist3_joint`，对应机械臂 6 个自由度。

### 网格文件（meshes/aubo_i16/）

网格按"编号 = 第几个 link"命名，`link0` 是底座，`link6` 是末端法兰，与上面 link 表一一对应：

| 目录 | 文件 | 作用 |
| --- | --- | --- |
| `collision/` | `link0.STL` ~ `link6.STL`（7 个） | **碰撞模型**，供 Gazebo 碰撞检测 / MoveIt 自碰撞检查用。用粗糙的 STL 是为了算得快。 |
| `visual/` | `link0.DAE` ~ `link6.DAE`（7 个） | **显示模型**，Gazebo / RViz 里看到的外观，URDF 里 `<mesh>` 引用的就是这些 `.DAE`。 |
| `visual/` | `link0.3ds` ~ `link6.3ds`（7 个） | 3ds Max **原始工程文件**，`.DAE` 是从它导出的，URDF 不直接引用，仅随官方包保留。 |

> 三种格式 21 个文件只需记一句：**`collision/*.STL` 用于碰撞、`visual/*.DAE` 用于显示、`visual/*.3ds` 是源头文件（不用管）**。

### 配置文件

| 文件 | 作用 |
| --- | --- |
| `config/aubo_controllers.yaml` | **控制器配置（核心）**。定义 `controller_manager` 下的两个控制器：`joint_trajectory_controller`（关节轨迹控制器，接收目标角度让手臂平滑运动）和 `joint_state_broadcaster`（关节状态广播器，把实际角度发到 `/joint_states`）。两个控制器都管理上面那 6 个关节。`aubo_i16_control.urdf` 的 `<gazebo>` 插件通过 `package://` 引用它。 |

### 启动文件（launch/）

| 文件 | 作用 |
| --- | --- |
| `launch/aubo_viewer.launch.py` | 官方自带的 RViz 可视化启动文件，靠 xacro 生成描述并启动 `joint_state_publisher_gui` + `robot_state_publisher` + RViz。**它引用的 `urdf/xacro/inc/aubo.xacro` 在精简版里不存在，本项目不用它**（要看模型直接 `ros2 launch aubo_moveit_config bringup.launch.py` 后在 RViz 加 RobotModel 即可）。 |
| `launch/load_aubo.launch` | ROS1 时代的 `roslaunch` XML 启动文件，仅把 URDF 加载为 `robot_description` 参数。ROS2 下已废弃，保留作参考。 |

### 脚本（scripts/）

| 文件 | 作用 |
| --- | --- |
| `scripts/move_demo.py` | **定点到定点（PTP）演示节点**。直接向话题 `/joint_trajectory_controller/joint_trajectory` 发布关节轨迹，让机械臂在 A 点（全 0）和 B 点（折臂姿态）之间来回运动。运行前提：`bringup.launch.py` 已起、控制器已激活。这是最简单、最底层控制机械臂的示例。 |
| `scripts/calibrate_urdf_dh.py` | **DH 参数校准脚本**。通过 `pyaubo_sdk` RPC 连真机，读取运动学校准补偿值（da/dalpha/dd/dtheta），生成一份"校准版" URDF（默认 `urdf/<robot>_calibrated.urdf`，不覆盖原文件）。纯仿真用不到，只有接真机时才需要。 |

### 其他

| 文件 | 作用 |
| --- | --- |
| `rviz/view_robot.rviz` | RViz 的界面布局配置（网格、视角等），`aubo_viewer.launch.py` 加载它。 |
| `xacro.sh` | 构建时被 `CMakeLists.txt` 自动调用：把 `urdf/*.urdf` 复制成 `*.urdf.xacro` 并加 xacro 命名空间、删掉 `<property>` 行（官方包处理 xacro 用）。正常使用无需手动执行。 |
| `ros1_xacro.sh` | ROS1 版的同类脚本，ROS2 下不会执行，保留作兼容。 |

---

## 二、aubo_moveit_config —— MoveIt 配置包

### 包级文件

| 文件 | 作用 |
| --- | --- |
| `package.xml` | 包元信息，声明依赖 moveit 相关组件（move_group、kinematics、planners、simple_controller_manager）以及 robot_state_publisher、ros_gz。 |
| `CMakeLists.txt` | 构建脚本，把 `config` 和 `launch` 两个目录安装到 `install/share/aubo_moveit_config/`。 |

### 配置文件（config/）

| 文件 | 作用 |
| --- | --- |
| `config/aubo_i16.srdf` | **语义描述（★实际生效的那份）**。定义：① 规划组 `aubo_arm`（从 `base_link` 到 `wrist3_Link` 的整条运动链）；② 两个预设位姿 `home`（全 0）和 `ready`（折臂）；③ 相邻 link 的自碰撞禁用表。`demo.launch.py` 里 `MoveItConfigsBuilder` 读的就是它。 |
| `config/joint_limits.yaml` | 6 个关节的速度/加速度上限（与 URDF 里的 `<limit>` 一致，MoveIt 规划时据此限速）。 |
| `config/kinematics.yaml` | **逆运动学（IK）求解器**：给末端位姿反解 6 个关节角，用的是 `TRAC_IK` 求解器。 |
| `config/moveit_controllers.yaml` | **MoveIt ↔ 控制器对接**：告诉 MoveIt 算好轨迹后，通过 `FollowJointTrajectory` 动作把轨迹发给 `joint_trajectory_controller` 去执行（对应 `aubo_description/config/aubo_controllers.yaml` 里定义的那个控制器）。 |
| `config/pilz_cartesian_limits.yaml` | Pilz 工业规划器的**笛卡尔限位**（平移/旋转速度、加减速）。仅当用 Pilz PTP 规划时才用到，用 OMPL 时不读。 |

### 启动文件（launch/）

| 文件 | 作用 |
| --- | --- |
| `launch/bringup.launch.py` | **仿真"身体"启动**。一次性拉起：① Gazebo（`empty` 世界）；② `/clock` 时钟桥（Gazebo 仿真时间 → ROS2）；③ `robot_state_publisher`（发布 TF + 模型）；④ 用 `ros_gz_sim create` 把 `aubo_i16_control.urdf` 生成到 Gazebo；⑤ 激活 `joint_trajectory_controller` 和 `joint_state_broadcaster` 两个控制器。 |
| `launch/demo.launch.py` | **运动规划"大脑"启动**。加载 SRDF / 运动学 / 关节限位 / 控制器对接等 MoveIt 配置，启动 `move_group` 节点。它自己不含仿真，需配合 `bringup.launch.py` 一起用。 |

> 两个 launch 的关系：`bringup.launch.py` = 机器人的"身体"（在 Gazebo 里动），`demo.launch.py` = 机器人的"大脑"（move_group 负责规划轨迹），大脑算完轨迹再交给身体执行。

---

## 环境要求

- Ubuntu 24.04 + ROS2 Jazzy（desktop）
- Gazebo Harmonic（`gz sim` 8.x）
- 依赖包（apt）：

```bash
sudo apt install \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-moveit \
  ros-jazzy-ros-gz
```

> 若要用 Pilz PTP 规划，另装 `ros-jazzy-pilz-industrial-motion-planner`

## 编译

```bash
mkdir -p ~/aubo_ws/src
cp -r aubo_description aubo_moveit_config ~/aubo_ws/src/
cd ~/aubo_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 运行（每个终端先 `source install/setup.bash`）

```bash
# 终端1：仿真（身体）—— Gazebo + 生成机器人 + 激活控制器
ros2 launch aubo_moveit_config bringup.launch.py

# 无 GPU / WSL 无头模式：
ros2 launch aubo_moveit_config bringup.launch.py gz_args:="empty.sdf -r -s"

# 终端2：运动规划（大脑）—— move_group
ros2 launch aubo_moveit_config demo.launch.py

# 终端3：跑一个最简单的定点运动示例（或你自己的脚本）
ros2 run aubo_description move_demo.py   # 若脚本已安装；否则 python3 直接跑
```

## 说明

- 控制器配置在 `aubo_description/config/aubo_controllers.yaml`；URDF 通过 `package://` 引用，跨机器可移植，无需改用户名路径。
- `aubo_description` 为 AUBO 官方包（BSD 协议），可合法随本仓库分发；`aubo_moveit_config` 为本项目自建。
