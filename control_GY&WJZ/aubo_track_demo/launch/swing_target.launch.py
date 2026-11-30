#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""摆动目标演示：Gazebo 里一个会摆的红方块（由 gz 系统插件驱动）。

    ros2 launch aubo_track_demo swing_target.launch.py
    ros2 launch aubo_track_demo swing_target.launch.py amp_deg:=15.0

驱动方式：`plugins/swing_pose_driver.cc` 在物理步（PreUpdate）里直接下发位姿，
跟随仿真步长（4 ms -> 250 Hz），没有 ROS 服务往返。

观察：
    ros2 topic hz /world/empty/pose/info

这个 launch 使用**固定** GZ_PARTITION（默认 aubo_swing），方便外部工具观察。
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


def _patched_target(src, amp_deg):
    """插件参数写在 SDF 里，只能靠文本替换来改摆幅。"""
    with open(src) as f:
        text = f.read()
    text = re.sub(r"<amplitude_deg>[^<]*</amplitude_deg>",
                  "<amplitude_deg>%.3f</amplitude_deg>" % amp_deg, text)
    dst = "/tmp/swing_target_amp.sdf"
    with open(dst, "w") as f:
        f.write(text)
    return dst


def generate_launch_description():
    pkg = get_package_share_directory("aubo_track_demo")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    world = os.path.join(pkg, "models", "aubo_fast.sdf")
    src_target = os.path.join(pkg, "models", "swing_target.sdf")
    # 插件由 aubo_track_demo_cpp 的 CMake 目标编译，装在它的 lib/ 下
    try:
        from ament_index_python.packages import get_package_prefix
        plugins = os.path.join(get_package_prefix("aubo_track_demo_cpp"), "lib")
    except Exception:
        plugins = os.path.join(pkg, "plugins")

    gz_args = LaunchConfiguration("gz_args")
    partition = LaunchConfiguration("partition")

    def spawn_target(context):
        amp = float(LaunchConfiguration("amp_deg").perform(context))
        path = _patched_target(src_target, amp)
        print("[swing_target] 摆幅 %.1f°，模型 %s" % (amp, path))
        return [Node(package="ros_gz_sim", executable="create",
                     name="spawn_swing_target",
                     arguments=["-world", "empty", "-name", "swing_target",
                                "-file", path],
                     output="screen")]

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_pkg, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items())

    clock = Node(
        package="ros_gz_bridge", executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"], output="screen")

    pose_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge",
        arguments=["/world/empty/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"],
        output="screen")

    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value=world + " -r",
                              description="WSL 无 GUI 用 '<world> -r -s'"),
        DeclareLaunchArgument("partition", default_value="aubo_swing"),
        DeclareLaunchArgument("amp_deg", default_value="5.0"),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", plugins),
        SetEnvironmentVariable("GZ_PARTITION", partition),
        gz_sim, clock, pose_bridge,
        TimerAction(period=2.0, actions=[OpaqueFunction(function=spawn_target)]),
    ])
