#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""摆动目标「表面跟随」演示：末端贴着摆动物体的正面外 2 cm 走。

    ros2 launch aubo_track_demo swing_track.launch.py
    ros2 launch aubo_track_demo swing_track.launch.py standoff:=0.02 amp_deg:=5.0

场景：
    摆球（60 mm 红方块）在 x–z 平面摆动，周期 T = 2π√(L/g)
    摆平面的法向是 y 轴；末端停在「垂直于摆平面」的那一面（−y 侧）外
    standoff 米处，工具 z 轴指向 +y，即正对该面
    目标点 = 摆球中心 + (0, −(standoff + 半边长), 0)
"""

import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable, TimerAction)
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
    dst = "/tmp/aubo_swing_track.urdf"
    with open(dst, "w") as f:
        f.write(text)
    return dst


def _patched_target(src, amp_deg):
    with open(src) as f:
        text = f.read()
    text = re.sub(r"<amplitude_deg>[^<]*</amplitude_deg>",
                  "<amplitude_deg>%.3f</amplitude_deg>" % amp_deg, text)
    dst = "/tmp/swing_track_target.sdf"
    with open(dst, "w") as f:
        f.write(text)
    return dst


def generate_launch_description():
    pkg = get_package_share_directory("aubo_track_demo")
    desc_pkg = get_package_share_directory("aubo_description")
    moveit_pkg = get_package_share_directory("aubo_moveit_config")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    src_target = os.path.join(pkg, "models", "swing_target.sdf")
    # 插件由 aubo_track_demo_cpp 的 CMake 目标编译，装在它的 lib/ 下
    try:
        from ament_index_python.packages import get_package_prefix
        plugins = os.path.join(get_package_prefix("aubo_track_demo_cpp"), "lib")
    except Exception:
        plugins = os.path.join(pkg, "plugins")

    gz_args = LaunchConfiguration("gz_args")
    standoff = ParameterValue(LaunchConfiguration("standoff"), value_type=float)

    urdf_path = _patched_urdf(desc_pkg)
    with open(urdf_path) as f:
        urdf_text = f.read()

    def spawn_models(context):
        amp = float(LaunchConfiguration("amp_deg").perform(context))
        target_path = _patched_target(src_target, amp)
        print("[swing_track] 摆幅 %.1f°，目标模型 %s" % (amp, target_path))
        return [
            Node(package="ros_gz_sim", executable="create", name="spawn_aubo_i16",
                 arguments=["-world", "empty", "-name", "aubo_i16", "-file", urdf_path],
                 output="screen"),
            Node(package="ros_gz_sim", executable="create", name="spawn_swing_target",
                 arguments=["-world", "empty", "-name", "swing_target",
                            "-file", target_path],
                 output="screen"),
        ]

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_pkg, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items())

    clock_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"], output="screen")

    rsp = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[{"robot_description": urdf_text,
                     "publish_frequency": 100.0, "use_sim_time": True}],
        output="screen")

    controllers = TimerAction(period=5.0, actions=[
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_trajectory_controller", "joint_state_broadcaster"],
             output="screen")])

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_pkg, "launch", "demo.launch.py")))

    follower = TimerAction(period=14.0, actions=[
        Node(package="aubo_track_demo", executable="pendulum_servo",
             name="pendulum_servo", output="screen",
             parameters=[{
                 "use_sim_time": True,
                 "pivot": [0.59, 0.0, 1.15],
                 "length": 0.65,
                 "amp_deg": ParameterValue(LaunchConfiguration("amp_deg"),
                                           value_type=float),
                 "duration": 15.0,
                 "control_rate": 30.0,
                 "waypoints": 60,
                 "lead": ParameterValue(LaunchConfiguration("lead"),
                                        value_type=float),
                 "lookahead": 8,
                 "standoff": standoff,          # 距正面 2 cm
                 "face_half": 0.03,             # 60 mm 方块半边长
                 # 摆平面是 x–z，其法向是 y。从 +y 侧接近、工具指向 −y，
                 # 正对"垂直于摆平面"的那一面。选这一侧是因为逆解分支里
                 # 第一轴 j1≈0.57（另一侧是 2.57），摆动幅度小、跟得上。
                 "approach_dir": [0.0, 1.0, 0.0],
                 "base_frame": "base_link",
                 "ee_link": "wrist3_Link",
                 "group_name": "aubo_arm",
                 "tool_z_dir": [0.0, -1.0, 0.0],  # 工具指向 −y（垂直于摆平面）
             }])])

    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value=_world_path() + " -r",
                              description="WSL 无 GUI 用 '<world> -r -s'"),
        DeclareLaunchArgument("amp_deg", default_value="5.0"),
        DeclareLaunchArgument("standoff", default_value="0.02"),
        DeclareLaunchArgument("lead", default_value="0.10",
                              description="前馈相位提前量（秒）；实测 0.25 反而更差"),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", plugins),
        SetEnvironmentVariable("GZ_PARTITION", "aubo_swing"),
        gz_sim, clock_bridge, rsp,
        TimerAction(period=3.0, actions=[OpaqueFunction(function=spawn_models)]),
        controllers, moveit, follower,
    ])
