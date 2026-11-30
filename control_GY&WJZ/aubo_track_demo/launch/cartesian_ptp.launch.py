#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三维定点演示启动：仿真 + 控制器 + move_group（提供 /compute_ik）+ cartesian_ptp。

    ros2 launch aubo_track_demo cartesian_ptp.launch.py
    ros2 launch aubo_track_demo cartesian_ptp.launch.py gz_args:="empty.sdf -r -s"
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


def _patched_urdf(desc_pkg):
    src = os.path.join(desc_pkg, "urdf", "aubo_i16_control.urdf")
    ctrl = os.path.join(desc_pkg, "config", "aubo_controllers.yaml")
    with open(src) as f:
        text = f.read()
    text = text.replace(
        "package://aubo_description/config/aubo_controllers.yaml", ctrl)
    text = text.replace("package://aubo_description/", desc_pkg + "/")
    dst = "/tmp/aubo_cartesian_ptp.urdf"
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
    desc_pkg = get_package_share_directory("aubo_description")
    moveit_pkg = get_package_share_directory("aubo_moveit_config")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    gz_args = LaunchConfiguration("gz_args")
    urdf_path = _patched_urdf(desc_pkg)
    with open(urdf_path) as f:
        urdf_text = f.read()

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_pkg, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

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

    spawn_robot = TimerAction(period=3.0, actions=[
        Node(
            package="ros_gz_sim",
            executable="create",
            name="spawn_aubo_i16",
            arguments=["-world", "empty", "-name", "aubo_i16", "-file", urdf_path],
            output="screen",
        )
    ])

    controllers = TimerAction(period=5.0, actions=[
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_trajectory_controller", "joint_state_broadcaster"],
            output="screen",
        )
    ])

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_pkg, "launch", "demo.launch.py")),
    )

    node = TimerAction(period=12.0, actions=[
        Node(
            package="aubo_track_demo",
            executable="cartesian_ptp",
            name="cartesian_ptp",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "duration": 4.0,
                "auto_timing": True,
                "joint_vmax": [3.107, 3.107, 4.660, 3.107, 3.107, 3.107],
                "joint_amax": [10.0, 10.0, 10.0, 10.0, 10.0, 10.0],
                "base_frame": "base_link",
                "ee_link": "wrist3_Link",
                "group_name": "aubo_arm",
                "tool_z_dir": [0.0, 0.0, -1.0],
                # 平铺的 (x,y,z)：y 和 z 都在变，所以不共面；末端朝下，手臂自然展开
                "points": [
                    0.45, 0.00, 0.45,
                    0.38, 0.15, 0.50,
                    0.32, 0.05, 0.60,
                    0.38, -0.15, 0.45,
                    0.45, 0.00, 0.45,
                ],
                "use_ground": True,
                "ground_z": -0.005,
                "check_segments": 10,
                "start_delay": 4.0,
            }],
        )
    ])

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
        node,
    ])
