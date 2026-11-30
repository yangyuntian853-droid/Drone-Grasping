#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""粗精分级跟踪仿真（专利实施例三）。

    ros2 launch aubo_track_demo grading_track.launch.py
    ros2 launch aubo_track_demo grading_track.launch.py amp_deg:=15.0 r:=0.06 R:=0.11

链路：
    Gazebo 摆动实体（插件 1000 Hz 驱动）
      → swing_vision（噪声 + 延迟 + 30 Hz，发 /vision/target）
      → grading_track（三段模式 + 双阈值滞回，只吃视觉）
      → 每周期写 /tmp/grading_track.csv
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _world_path():
    try:
        return os.path.join(
            get_package_share_directory("aubo_track_demo"), "models", "aubo_fast.sdf")
    except Exception:
        return "empty.sdf"


def _patched_urdf(desc_pkg):
    src = os.path.join(desc_pkg, "urdf", "aubo_i16_control.urdf")
    ctrl = os.path.join(desc_pkg, "config", "aubo_controllers.yaml")
    with open(src) as f:
        text = f.read()
    text = text.replace("package://aubo_description/config/aubo_controllers.yaml", ctrl)
    text = text.replace("package://aubo_description/", desc_pkg + "/")
    dst = "/tmp/aubo_grading.urdf"
    with open(dst, "w") as f:
        f.write(text)
    return dst


def generate_launch_description():
    pkg = get_package_share_directory("aubo_track_demo")
    desc_pkg = get_package_share_directory("aubo_description")
    moveit_pkg = get_package_share_directory("aubo_moveit_config")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    swing = os.path.join(pkg, "models", "swing_target.sdf")
    # 插件由 aubo_track_demo_cpp 的 CMake 目标编译，装在它的 lib/ 下
    try:
        from ament_index_python.packages import get_package_prefix
        plugins = os.path.join(get_package_prefix("aubo_track_demo_cpp"), "lib")
    except Exception:
        plugins = os.path.join(pkg, "plugins")
    urdf_path = _patched_urdf(desc_pkg)
    with open(urdf_path) as f:
        urdf_text = f.read()

    gz_args = LaunchConfiguration("gz_args")
    amp = ParameterValue(LaunchConfiguration("amp_deg"), value_type=float)
    r = ParameterValue(LaunchConfiguration("r"), value_type=float)
    R = ParameterValue(LaunchConfiguration("R"), value_type=float)
    r0 = ParameterValue(LaunchConfiguration("r0"), value_type=float)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_pkg, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items())

    clock = Node(
        package="ros_gz_bridge", executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"], output="screen")

    rsp = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[{"robot_description": urdf_text,
                     "publish_frequency": 100.0, "use_sim_time": True}],
        output="screen")

    spawn = TimerAction(period=3.0, actions=[
        Node(package="ros_gz_sim", executable="create", name="spawn_aubo_i16",
             arguments=["-world", "empty", "-name", "aubo_i16", "-file", urdf_path],
             output="screen"),
        Node(package="ros_gz_sim", executable="create", name="spawn_swing_target",
             arguments=["-world", "empty", "-name", "swing_target", "-file", swing],
             output="screen"),
    ])

    controllers = TimerAction(period=5.0, actions=[
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_trajectory_controller", "joint_state_broadcaster"],
             output="screen")])

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_pkg, "launch", "demo.launch.py")))

    vision = TimerAction(period=10.0, actions=[
        Node(package="aubo_track_demo", executable="swing_vision",
             name="swing_vision", output="screen",
             parameters=[{
                 "use_sim_time": True,
                 "pivot": [0.59, 0.0, 1.15],
                 "length": 0.65,
                 "amp_deg": amp,
                 "rate": 30.0,
                 "noise_mm": 2.0,
                 "latency_ms": 100.0,
             }])])

    control = TimerAction(period=14.0, actions=[
        Node(package="aubo_track_demo", executable="grading_track",
             name="grading_track", output="screen",
             parameters=[{
                 "use_sim_time": True,
                 "r": r, "R": R, "r0": r0,
                 "auto_buffer": True, "t_lat": 0.10,
                 "buffer_min": 0.05, "buffer_m": 0.02,
                 "n_confirm": 2,
                 "delta1": 0.0175, "delta2": 0.035, "n_lost": 2,
                 "face_half": 0.04, "standoff": 0.0,
                 "approach_dir": [-1.0, 0.0, 0.0],
                 "control_rate": 30.0, "approach_rate": 15.0,
                 "lookahead": 8, "fk_every": 3, "duration": 18.0,
                 "base_frame": "base_link",
                 "ee_link": "wrist3_Link",
                 "group_name": "aubo_arm",
                 "tool_mode": "down",
                 "csv_path": "/tmp/grading_track.csv",
             }])])

    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value=_world_path() + " -r",
                              description="WSL 无 GUI 用 '<world> -r -s'"),
        DeclareLaunchArgument("amp_deg", default_value="15.0"),
        DeclareLaunchArgument("r", default_value="0.060"),
        DeclareLaunchArgument("R", default_value="0.110"),
        DeclareLaunchArgument("r0", default_value="0.030"),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", plugins),
        gz_sim, clock, rsp, spawn, controllers, moveit, vision, control,
    ])
