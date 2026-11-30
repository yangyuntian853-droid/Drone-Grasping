#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单摆跟踪演示（30 Hz 控制环）。

    ros2 launch aubo_track_demo pendulum_servo.launch.py
    ros2 launch aubo_track_demo pendulum_servo.launch.py amp_deg:=8.0
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
import time as _time
import subprocess
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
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
    text = text.replace(
        "package://aubo_description/config/aubo_controllers.yaml", ctrl)
    text = text.replace("package://aubo_description/", desc_pkg + "/")
    dst = "/tmp/aubo_pendulum_servo.urdf"
    with open(dst, "w") as f:
        f.write(text)
    return dst


try:
    subprocess.run(
        ["bash", "-c",
         "pkill -9 -x ruby 2>/dev/null; pkill -9 -f 'gz-sim' 2>/dev/null; true"],
        timeout=5)
except Exception:
    pass

GZ_PARTITION = "aubo_%d" % int(_time.time())


def generate_launch_description():
    desc_pkg = get_package_share_directory("aubo_description")
    moveit_pkg = get_package_share_directory("aubo_moveit_config")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    gz_args = LaunchConfiguration("gz_args")
    amp = ParameterValue(LaunchConfiguration("amp_deg"), value_type=float)

    urdf_path = _patched_urdf(desc_pkg)
    with open(urdf_path) as f:
        urdf_text = f.read()

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_pkg, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items())

    clock_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            # 末端真值位姿（SceneBroadcaster ~60Hz），替代 /compute_fk 服务调用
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
             output="screen")])

    controllers = TimerAction(period=5.0, actions=[
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_trajectory_controller", "joint_state_broadcaster"],
             output="screen")])

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_pkg, "launch", "demo.launch.py")))

    servo = TimerAction(period=14.0, actions=[
        Node(package="aubo_track_demo", executable="pendulum_servo",
             name="pendulum_servo", output="screen",
             parameters=[{
                 "use_sim_time": True,
                 "pivot": [0.45, 0.0, 1.15],
                 "length": 0.65,
                 "amp_deg": amp,
                 "duration": 15.0,
                 "control_rate": 30.0,
                 "waypoints": 60,
                 "base_frame": "base_link",
                 "ee_link": "wrist3_Link",
                 "group_name": "aubo_arm",
                 "tool_z_dir": [0.0, 0.0, -1.0],
             }])])

    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value=_world_path() + " -r",
                              description="WSL 无 GUI 用 'xxx.sdf -r -s'"),
        DeclareLaunchArgument("amp_deg", default_value="5.0"),
        SetEnvironmentVariable("GZ_PARTITION", GZ_PARTITION),
        gz_sim, clock_bridge, rsp, spawn, controllers, moveit, servo,
    ])
