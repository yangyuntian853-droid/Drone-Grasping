#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C++ 版三维定点演示（对应 cartesian_ptp.launch.py，节点换成 cartesian_ptp_node）。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
    dst = "/tmp/aubo_cpp_cartesian.urdf"
    with open(dst, "w") as f:
        f.write(text)
    return dst


def generate_launch_description():
    desc_pkg = get_package_share_directory("aubo_description")
    moveit_pkg = get_package_share_directory("aubo_moveit_config")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    urdf_path = _patched_urdf(desc_pkg)
    with open(urdf_path) as f:
        urdf_text = f.read()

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

    demo = TimerAction(period=14.0, actions=[
        Node(package="aubo_track_demo_cpp", executable="cartesian_ptp_node",
             name="cartesian_ptp", output="screen",
             parameters=[{
                 "use_sim_time": True,
                 # 5 点不共面（y、z 都在变），首尾同一点
                 "points": [0.45, 0.00, 0.45,
                            0.38, 0.15, 0.50,
                            0.32, 0.05, 0.60,
                            0.38, -0.15, 0.45,
                            0.45, 0.00, 0.45],
                 "tool_z_x": 0.0, "tool_z_y": 0.0, "tool_z_z": -1.0,
                 "base_frame": "base_link", "ee_link": "wrist3_Link",
                 "group_name": "aubo_arm",
                 "max_attempts": 3, "tolerance": 0.005,
             }])])

    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value=_world_path() + " -r",
                              description="WSL 无 GUI 用 '<world> -r -s'"),
        gz, clock, rsp, spawn, controllers, moveit, demo,
    ])
