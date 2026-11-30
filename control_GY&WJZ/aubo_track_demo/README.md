# aubo_track_demo —— 静基座 + 动态目标"由远及近"接近演示

粗精分级流程的最小可跑实现：**MoveIt 规划 → 笛卡尔直线 → 判据 R → 精级冲刺**。
目标点默认**静止**（`hover_amp: 0.0`），但整条链路、判据、切换逻辑与"抓动态目标"完全一致
（把 `hover_amp` 改成 0.02 就是伪动态版本）。

---

## 1. 目录

```
aubo_track_demo/
├── aubo_track_demo/
│   ├── geometry_utils.py      向量/旋转工具（不依赖 numpy / scipy）
│   ├── target_source.py       目标真值：机腹中心（可配静止或小幅摆动）
│   ├── vision_sim.py          视觉仿真：0.1s 延迟 + 1mm 噪声
│   └── approach_controller.py 状态机 + 判据 + 接近执行（核心）
├── launch/track_demo.launch.py 一键启动（自带 bringup，含 URDF 修补）
├── models/target_plate.sdf     目标板 1m x 0.2m
└── README.md
```

## 2. 几何

| 量 | 值 |
|---|---|
| 机腹中心 | `(0.55, 0.00, 0.52)`，距 base 原点 **0.757 m ≈ 0.78 × 967.5mm** |
| 机腹外法向 | `(-1, 0, 0)`（正对机器人） |
| 正对点 p_app | 法向外 250mm → `(0.30, 0, 0.52)` |
| 终点 | 法向外 10mm → `(0.54, 0, 0.52)` |
| 判据切换点 | `d_n = d_switch = 0.15 m` |

## 3. 话题 / 服务接口

| 方向 | 名称 | 类型 |
|---|---|---|
| 话题 | `/target/truth` | `geometry_msgs/PoseStamped` |
| 话题 | `/vision/target_pose` | `geometry_msgs/PoseStamped`（延迟+噪声） |
| 话题 | `/approach/state` | `std_msgs/String` |
| 服务 | `/compute_ik` | `moveit_msgs/GetPositionIK` |
| 动作 | `/move_action` | `moveit_msgs/MoveGroup`（plan_only） |
| 动作 | `/joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` |

## 4. 编译与运行

```bash
source /opt/ros/jazzy/setup.bash
cd ~/aubo_ws
colcon build --symlink-install --packages-select aubo_track_demo
source install/setup.bash

# 有 GUI
ros2 launch aubo_track_demo track_demo.launch.py

# WSL 无 GUI（更快）
ros2 launch aubo_track_demo track_demo.launch.py gz_args:="empty.sdf -r -s"
```

### 预期日志

```
[STATE] IDLE -> S1_COARSE_FAR   (vision + services ready)
start: ee=(0.0, -0.295, 1.131)  d_n=0.701m
MoveIt planning to (0.45, 0.0, 0.3) ...
plan OK: 38 points
tracking check: max|cmd-actual| = ...
S1 done (ok=True), ee=(...), |ee-p_app|=...
[STATE] S1_COARSE_FAR -> S2_COARSE_NEAR
coarse near: 68 points to d_n=0.150
[SWITCH] d_n=0.150 ... -> FINE
[STATE] S2_COARSE_NEAR -> S3_FINE_SERVO
fine servo: 94 points, ... mm to go
fine top-up #1 ...
*** CONTACT *** standoff = ... mm
[STATE] S3_FINE_SERVO -> DONE
```

## 5. 参数（都在 launch 里）

| 参数 | 默认 | 说明 |
|---|---|---|
| `standoff_approach` | 0.25 | 正对点距机腹 |
| `standoff_final` | 0.010 | 最终停距机腹 1cm |
| `t_pred` | 0.10 | 短时预判窗口 |
| `r_in` / `r_out` | 3 / 5 | 切换阈值（滞回） |
| `d_switch` | 0.15 | `v_n` 过小时的退化判据 |
| `v_min` | 0.01 | 退化判定阈值 (m/s) |
| `lpf_tau` | 0.15 | 粗级低通时间常数 |
| `path_speed` | 0.04 | 粗级直线速度 (m/s) |
| `fine_speed` | 0.06 | 精级速度 (m/s) |
| `step` | 0.003 | 笛卡尔插值步长 (m) |
| `hover_amp` | 0.0 | 目标摆动幅度 |

## 6. 已知问题（重要）

1. **原 URDF 有硬伤**：`<parameters>package://aubo_description/config/aubo_controllers.yaml</parameters>`
   会被 gz_ros2_control 原样传给 rclcpp，rcl 不认识 `package://`，Gazebo 直接 abort。
   launch 里已自动把 `package://` 替换成绝对路径写到 `/tmp` 再 spawn，**不改原始 URDF**。
   你自己的 `bringup.launch.py` 仍然会踩这个坑，建议一并修掉。

2. **目标点不能随意选，必须落在手臂"自然前伸"的可达区**
   最初把机腹放在 `(0.70, 0, 0.30)`，Gazebo 里手臂会在 upperArm ≈ **-1.79 rad** 处
   被卡住（每条轨迹都停在同一角度，与速度无关），表现为"末段永远差 0.6 rad"。
   这不是控制器问题：`joint_sweep` 用 0.2 rad/s 单独测每个关节时是精确到 0.000 rad 的。
   换成 `(0.55, 0, 0.52)`（手臂自然前伸）后，跟踪误差降到 **0.003 rad**，落点误差 6.9mm。
   → 选目标点前先用 `model_check.launch.py` 确认那个姿态在 Gazebo 里真的能到。

3. **规划速度缩放到 0.05**（`plan_speed_scale`）。0.3 时 Gazebo 跟不上，轨迹会"看起来执行完了"。

4. **Gazebo 里的目标板不会跟着 `hover_amp` 动**，只有视觉/控制回路里的目标在动。

5. 目标板没有 collision 几何；末端没有建模吸盘，`wrist3_Link` 法兰即 TCP。
