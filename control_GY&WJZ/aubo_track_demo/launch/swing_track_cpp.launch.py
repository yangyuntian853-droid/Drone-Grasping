#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C++ 版摆动目标表面跟随（对应 swing_track.launch.py，节点换成 pendulum_track_node）。

几何与 Python 版一致：摆平面 x–z，法向 y；末端停在 +y 侧、工具朝 −y，
即正对"垂直于摆平面"的那一面，间隔 standoff。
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
    dst = "/tmp/aubo_cpp_swing.urdf"
    with open(dst, "w") as f:
        f.write(text)
    return dst


def generate_launch_description():
    pkg = get_package_share_directory("aubo_track_demo")
    desc_pkg = get_package_share_directory("aubo_description")
    moveit_pkg = get_package_share_directory("aubo_moveit_config")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    urdf_path = _patched_urdf(desc_pkg)
    with open(urdf_path) as f:
        urdf_text = f.read()

    standoff = ParameterValue(LaunchConfiguration("standoff"), value_type=float)
    amp = ParameterValue(LaunchConfiguration("amp_deg"), value_type=float)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_pkg, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": LaunchConfiguration("gz_args")}.items())

    clock = Node(package="ros_gz_bridge", executable="parameter_bridge",
                 arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"], output="screen")

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"robot_description": urdf_text,
                            "publish_frequency": 100.0, "use_sim_time": True}],
               output="screen")

    spawn = TimerAction(period=3.0, actions=[
        Node(package="ros_gz_sim", executable="create", name="spawn_aubo_i16",
             arguments=["-world", "empty", "-name", "aubo_i16", "-file", urdf_path],
             output="screen")])

    controllers = TimerAction(period=5.0, actions=[
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_trajectory_controller", "joint_state_broadcaster"],
             output="screen")])

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_pkg, "launch", "demo.launch.py")))

    follow = TimerAction(period=14.0, actions=[
        Node(package="aubo_track_demo_cpp", executable="pendulum_track_node",
             name="pendulum_servo", output="screen",
             parameters=[{
                 "use_sim_time": True,
                 "pivot": [0.59, 0.0, 1.15],
                 "length": 0.65,
                 "amp_deg": amp,
                 "waypoints": 60,
                 "lead": 0.10,
                 "lookahead": 8,
                 "control_rate": 30.0,
                 "duration": 15.0,
                 "face_half": 0.03,
                 "standoff": standoff,
                 "approach_dir": [0.0, 1.0, 0.0],
                 "tool_z_x": 0.0, "tool_z_y": -1.0, "tool_z_z": 0.0,
                 "base_frame": "base_link", "ee_link": "wrist3_Link",
                 "group_name": "aubo_arm",
                 "home_pose": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                 "return_home": True,
             }])])

    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value=_world_path() + " -r",
                              description="WSL 无 GUI 用 '<world> -r -s'"),
        DeclareLaunchArgument("standoff", default_value="0.02"),
        DeclareLaunchArgument("amp_deg", default_value="5.0"),
        gz, clock, rsp, spawn, controllers, moveit, follow,
    ])
