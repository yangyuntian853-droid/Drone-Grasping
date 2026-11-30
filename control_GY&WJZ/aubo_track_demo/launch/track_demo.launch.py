#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""一键启动：Gazebo + 机器人 + 控制器 + MoveIt + 目标板 + 感知/控制器节点。

重要（踩过的坑）
----------------
官方 aubo_i16_control.urdf 里控制器配置写的是
    <parameters>package://aubo_description/config/aubo_controllers.yaml</parameters>
gz_ros2_control 会把这个字符串原样传给 rclcpp 当 --params-file，而 rcl 不认识
package:// 前缀 -> Gazebo 直接 abort。
这里在启动时把 package:// 全部替换成真实绝对路径（顺带修好网格加载），
写到 /tmp 下再 spawn，不修改原始 URDF。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import SetEnvironmentVariable, ExecuteProcess
import time as _time
import subprocess
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 机腹中心：(0.55, 0, 0.52) -> 距 base_link 原点 0.757m ≈ 0.78 x 967.5mm
BELLY = [0.55, 0.0, 0.52]
NORMAL = [-1.0, 0.0, 0.0]


def _patched_urdf(desc_pkg):
    """把 package:// 路径替换成真实绝对路径，返回临时 URDF 路径。"""
    src = os.path.join(desc_pkg, "urdf", "aubo_i16_control.urdf")
    ctrl = os.path.join(desc_pkg, "config", "aubo_controllers.yaml")
    with open(src) as f:
        text = f.read()
    text = text.replace(
        "package://aubo_description/config/aubo_controllers.yaml", ctrl)
    text = text.replace("package://aubo_description/", desc_pkg + "/")
    dst = "/tmp/aubo_track_demo_control.urdf"
    with open(dst, "w") as f:
        f.write(text)
    return dst


# ---- 时间隔离 ----
# 1) 启动前同步清场：杀掉残留的 Gazebo，避免多个 /clock 源
try:
    subprocess.run(
        ["bash", "-c",
         "pkill -9 -x ruby 2>/dev/null; pkill -9 -f 'gz-sim' 2>/dev/null; true"],
        timeout=5)
except Exception:
    pass

# 2) 每次启动用独立 GZ_PARTITION：旧实例即使活着也看不见这个新的
GZ_PARTITION = "aubo_%d" % int(_time.time())


def _world_path():
    """自带的 4ms 步长世界文件（提高实时因子）。"""
    try:
        return os.path.join(
            get_package_share_directory("aubo_track_demo"), "models", "aubo_fast.sdf")
    except Exception:
        return "empty.sdf"


def generate_launch_description():
    pkg = get_package_share_directory("aubo_track_demo")
    desc_pkg = get_package_share_directory("aubo_description")
    moveit_pkg = get_package_share_directory("aubo_moveit_config")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    gz_args = LaunchConfiguration("gz_args")
    urdf_path = _patched_urdf(desc_pkg)
    with open(urdf_path) as f:
        urdf_text = f.read()

    # ---- 1) Gazebo ----
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_pkg, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    # ---- 2) 时钟桥 ----
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    # ---- 3) robot_state_publisher ----
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": urdf_text,
            "publish_frequency": 100.0,
            "use_sim_time": True,
        }],
        output="screen",
    )

    # ---- 4) 生成机器人 ----
    spawn_robot = TimerAction(period=3.0, actions=[
        Node(
            package="ros_gz_sim",
            executable="create",
            name="spawn_aubo_i16",
            arguments=["-world", "empty", "-name", "aubo_i16", "-file", urdf_path],
            output="screen",
        )
    ])

    # ---- 5) 控制器 ----
    controllers = TimerAction(period=5.0, actions=[
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_trajectory_controller", "joint_state_broadcaster"],
            output="screen",
        )
    ])

    # ---- 6) 规划大脑（提供 /compute_ik、/move_action）----
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_pkg, "launch", "demo.launch.py")),
    )

    # ---- 7) 目标板 1m x 0.2m ----
    spawn_plate = TimerAction(period=6.0, actions=[
        Node(
            package="ros_gz_sim",
            executable="create",
            name="spawn_target_plate",
            arguments=[
                "-world", "empty",
                "-name", "target_plate",
                "-file", os.path.join(pkg, "models", "target_plate.sdf"),
            ],
            output="screen",
        )
    ])

    # ---- 8) 感知 + 控制 ----
    target_source = Node(
        package="aubo_track_demo",
        executable="target_source",
        name="target_source",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "motion_mode": "pendulum",   # static | pendulum
            "target_point": BELLY,
            "surface_normal": NORMAL,
            "pendulum_length": 0.8,      # 与 vision 包一致
            "pendulum_amp_deg": 5.0,     # 摆幅；25deg 时弧长 ±0.34m、峰值 1.2m/s
            "publish_rate": 50.0,
            "frame_id": "base_link",
        }],
    )

    vision_sim = Node(
        package="aubo_track_demo",
        executable="vision_sim",
        name="vision_sim",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "latency": 0.10,      # 0.1s 端到端延迟
            "noise_std": 0.0010,  # 1mm 噪声
            "publish_rate": 30.0,
            "frame_id": "base_link",
        }],
    )

    controller = Node(
        package="aubo_track_demo",
        executable="approach_controller",
        name="approach_controller",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            # 几何
            "base_frame": "base_link",
            "ee_link": "wrist3_Link",
            "group_name": "aubo_arm",
            "belly_point": BELLY,
            "surface_normal": NORMAL,
            "standoff_final": 0.010,     # 最终停：距机腹 1cm
            "standoff_approach": 0.25,   # 正对点：距机腹 250mm
            # 判据
            "t_pred": 0.10,
            "r_in": 3.0,
            "r_out": 5.0,
            "d_switch": 0.15,
            "v_min": 0.01,
            # 控制
            "lpf_tau": 0.15,
            "path_speed": 0.04,
            "fine_speed": 0.06,
            "step": 0.003,
            "reach_tol": 0.002,
            "start_delay": 3.0,
        }],
    )

    mission = TimerAction(period=9.0, actions=[target_source, vision_sim, controller])

    return LaunchDescription([
        DeclareLaunchArgument(
            "gz_args", default_value=_world_path() + " -r",
            description="gz sim 参数；WSL 无 GUI 时用 'empty.sdf -r -s'",
        ),
        SetEnvironmentVariable('GZ_PARTITION', GZ_PARTITION),
        gz_sim,
        clock_bridge,
        rsp,
        spawn_robot,
        controllers,
        moveit,
        spawn_plate,
        mission,
    ])
