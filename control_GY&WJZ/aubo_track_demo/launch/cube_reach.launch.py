#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""「看到 → 规划 → 贴合」最小闭环验证（B 方案：解析相机）。

    ros2 launch aubo_track_demo cube_reach.launch.py
    ros2 launch aubo_track_demo cube_reach.launch.py standoff:=0.03

链路：
    Gazebo 里的静态立方体
      → cube_vision（真值 + 噪声 + 延迟，30Hz，发 /vision/target）
      → reach_cube（只用视觉估计做 IK 与运动）
      → 末端停在该立方体朝机械臂那一面外 standoff 米

验收标准：reach_cube **不读** Gazebo 真值、不读模型文件坐标。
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
    dst = "/tmp/aubo_cube_reach.urdf"
    with open(dst, "w") as f:
        f.write(text)
    return dst


def generate_launch_description():
    pkg = get_package_share_directory("aubo_track_demo")
    desc_pkg = get_package_share_directory("aubo_description")
    moveit_pkg = get_package_share_directory("aubo_moveit_config")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    cube = os.path.join(pkg, "models", "target_cube.sdf")
    urdf_path = _patched_urdf(desc_pkg)
    with open(urdf_path) as f:
        urdf_text = f.read()

    gz_args = LaunchConfiguration("gz_args")
    standoff = ParameterValue(LaunchConfiguration("standoff"), value_type=float)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_pkg, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items())

    bridges = Node(
        package="ros_gz_bridge", executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/world/empty/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        ],
        output="screen")

    rsp = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[{"robot_description": urdf_text,
                     "publish_frequency": 100.0, "use_sim_time": True}],
        output="screen")

    spawn = TimerAction(period=3.0, actions=[
        Node(package="ros_gz_sim", executable="create", name="spawn_aubo_i16",
             arguments=["-world", "empty", "-name", "aubo_i16", "-file", urdf_path],
             output="screen"),
        Node(package="ros_gz_sim", executable="create", name="spawn_target_cube",
             arguments=["-world", "empty", "-name", "target_cube", "-file", cube],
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
        SetEnvironmentVariable("AUBO_TARGET_SDF", cube),
        Node(package="aubo_track_demo", executable="cube_vision",
             name="cube_vision", output="screen",
             parameters=[{
                 "use_sim_time": True,
                 "entity": "target_cube",
                 "rate": 30.0,
                 "noise_mm": 2.0,
                 "latency_ms": 100.0,
             }])])

    control = TimerAction(period=14.0, actions=[
        Node(package="aubo_track_demo", executable="reach_cube",
             name="reach_cube", output="screen",
             parameters=[{
                 "use_sim_time": True,
                 "face_half": 0.04,
                 "standoff": standoff,
                 "tool_mode": ParameterValue(
                     LaunchConfiguration("tool_mode"), value_type=str),
                 "base_frame": "base_link",
                 "ee_link": "wrist3_Link",
                 "group_name": "aubo_arm",
             }])])

    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value=_world_path() + " -r",
                              description="WSL 无 GUI 用 '<world> -r -s'"),
        DeclareLaunchArgument("standoff", default_value="0.02"),
        DeclareLaunchArgument("tool_mode", default_value="x",
                              description="工具朝向：x（正对物体）或 down（朝下）"),
        gz_sim, bridges, rsp, spawn, controllers, moveit, vision, control,
    ])
