#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""最小验证启动：只把模型放进 Gazebo，然后让 6 个关节逐个动一下。

不含 MoveIt、不含目标板、不含任何接近逻辑。
用来单独回答一个问题：模型 + 控制器到底跟不跟指令。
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
from launch_ros.parameter_descriptions import ParameterValue


def _patched_urdf(desc_pkg):
    """把 package:// 换成真实绝对路径（否则 gz_ros2_control 会让 Gazebo abort）。"""
    src = os.path.join(desc_pkg, "urdf", "aubo_i16_control.urdf")
    ctrl = os.path.join(desc_pkg, "config", "aubo_controllers.yaml")
    with open(src) as f:
        text = f.read()
    text = text.replace(
        "package://aubo_description/config/aubo_controllers.yaml", ctrl)
    text = text.replace("package://aubo_description/", desc_pkg + "/")
    dst = "/tmp/aubo_model_check.urdf"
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

    sweep = TimerAction(period=9.0, actions=[
        Node(
            package="aubo_track_demo",
            executable="joint_sweep",
            name="joint_sweep",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "delta": ParameterValue(LaunchConfiguration("delta"), value_type=float),
                "duration": 1.5,     # 用 1.5 仿真秒走完
                "settle": 1.0,       # 停稳后再测量
                "start_delay": 2.0,
            }],
        )
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            "gz_args", default_value=_world_path() + " -r",
            description="gz sim 参数；WSL 无 GUI 时用 'empty.sdf -r -s'",
        ),
        DeclareLaunchArgument(
            "delta", default_value="0.30",
            description="每个关节相对当前值转动多少弧度（负数反向）",
        ),
        SetEnvironmentVariable('GZ_PARTITION', GZ_PARTITION),
        gz_sim,
        clock_bridge,
        rsp,
        spawn_robot,
        controllers,
        sweep,
    ])
