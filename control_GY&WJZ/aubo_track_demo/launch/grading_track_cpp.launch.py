#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C++ 版粗精分级跟踪（对应 grading_track.launch.py，节点换成 grading_track_node）。

C++ RGB-D 观测与双阈值控制：
    Gazebo RGB-D 图像 → rgbd_target_node（C++）→ /vision/target
      → grading_track_node（C++）→ 关节轨迹 → 控制器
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
            get_package_share_directory("aubo_track_demo"), "models", "grading_rgbd.sdf")
    except Exception:
        return "empty.sdf"


def _patched_urdf(desc_pkg):
    src = os.path.join(desc_pkg, "urdf", "aubo_i16_control.urdf")
    ctrl = os.path.join(desc_pkg, "config", "aubo_controllers.yaml")
    with open(src) as f:
        text = f.read()
    text = text.replace("package://aubo_description/config/aubo_controllers.yaml", ctrl)
    text = text.replace("package://aubo_description/", desc_pkg + "/")
    dst = "/tmp/aubo_cpp_grading.urdf"
    with open(dst, "w") as f:
        f.write(text)
    return dst


def generate_launch_description():
    pkg = get_package_share_directory("aubo_track_demo")
    desc_pkg = get_package_share_directory("aubo_description")
    moveit_pkg = get_package_share_directory("aubo_moveit_config")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    # Patch only a temporary copy: amp_deg now drives the physical target too.
    import xml.etree.ElementTree as ET
    from launch.actions import OpaqueFunction
    def spawn_swing(context):
        tree = ET.parse(os.path.join(pkg, "models", "swing_target.sdf"))
        tree.getroot().find("model/plugin/amplitude_deg").text = LaunchConfiguration("amp_deg").perform(context)
        swing = "/tmp/aubo_grading_swing.sdf"
        tree.write(swing)
        return [Node(package="ros_gz_sim", executable="create", name="spawn_swing_target",
                     arguments=["-world", "empty", "-name", "swing_target", "-file", swing], output="screen")]
    # 插件由 aubo_track_demo_cpp 的 CMake 目标编译，装在它的 lib/ 下
    try:
        from ament_index_python.packages import get_package_prefix
        plugins = os.path.join(get_package_prefix("aubo_track_demo_cpp"), "lib")
    except Exception:
        plugins = os.path.join(pkg, "plugins")
    urdf_path = _patched_urdf(desc_pkg)
    with open(urdf_path) as f:
        urdf_text = f.read()

    amp = ParameterValue(LaunchConfiguration("amp_deg"), value_type=float)
    r = ParameterValue(LaunchConfiguration("r"), value_type=float)
    R = ParameterValue(LaunchConfiguration("R"), value_type=float)
    r0 = ParameterValue(LaunchConfiguration("r0"), value_type=float)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_pkg, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": LaunchConfiguration("gz_args")}.items())

    clock = Node(package="ros_gz_bridge", executable="parameter_bridge",
                 arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                            "/grading_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
                            "/grading_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
                            "/grading_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"], output="screen")

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"robot_description": urdf_text,
                            "publish_frequency": 100.0, "use_sim_time": True}],
               output="screen")

    spawn = TimerAction(period=3.0, actions=[
        Node(package="ros_gz_sim", executable="create", name="spawn_aubo_i16",
             arguments=["-world", "empty", "-name", "aubo_i16", "-file", urdf_path],
             output="screen"),
        OpaqueFunction(function=spawn_swing),
    ])

    controllers = TimerAction(period=5.0, actions=[
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_trajectory_controller", "joint_state_broadcaster"],
             output="screen")])

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_pkg, "launch", "demo.launch.py")))

    # All observation, estimation and control algorithms run in C++.
    vision = TimerAction(period=8.0, actions=[
        Node(package="aubo_track_demo_cpp", executable="rgbd_target_node",
             name="rgbd_target", output="screen", parameters=[{
                 "use_sim_time": True, "target_side": 0.06,
                 "latency_ms": 100.0,
                 "camera_position": [0.20, -0.60, 0.50],
                 "camera_rpy": [0.0, 0.0, 0.994837674],
             }])])
    control = TimerAction(period=14.0, actions=[
        Node(package="aubo_track_demo_cpp", executable="grading_track_node",
             name="grading_track", output="screen",
             parameters=[{
                 "use_sim_time": True, "robot_description": urdf_text,
                 "r": r, "R": R, "r0": r0,
                 "delta1": ParameterValue(LaunchConfiguration("delta1"), value_type=float),
                 "delta2": ParameterValue(LaunchConfiguration("delta2"), value_type=float),
                 "auto_buffer": True,
                 "t_lat": 0.10, "t_servo": 0.10,
                 "buffer_min": 0.05, "buffer_max": 0.25, "buffer_m": 0.02,
                 "n_confirm": 2, "extend_timeout": 0.8,
                 "face_half": 0.03, "standoff": 0.01,
                 "approach_dir": [0.0, -1.0, 0.0],
                 "enable_final_approach": ParameterValue(LaunchConfiguration("enable_final_approach"), value_type=bool),
                 "control_rate": ParameterValue(LaunchConfiguration("fine_rate"), value_type=float), "approach_rate": 15.0,
                 "diagnostic_acceleration_multiplier": ParameterValue(LaunchConfiguration("diagnostic_acceleration_multiplier"), value_type=float),
                 "speed_scale": ParameterValue(LaunchConfiguration("speed_scale"), value_type=float),
                 "acceleration_scale": ParameterValue(LaunchConfiguration("acceleration_scale"), value_type=float),
                 "duration": ParameterValue(LaunchConfiguration("duration"), value_type=float),
                 "csv_path": "/tmp/grading_track.csv",
                 "base_frame": "base_link", "ee_link": "wrist3_Link",
                 "group_name": "aubo_arm",
             }])])

    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value=_world_path() + " -r",
                              description="WSL 无 GUI 用 '<world> -r -s'"),
        DeclareLaunchArgument("amp_deg", default_value="5.0"),
        DeclareLaunchArgument("duration", default_value="30.0"),
        DeclareLaunchArgument("fine_rate", default_value="60.0"),
        DeclareLaunchArgument("diagnostic_acceleration_multiplier", default_value="1.0"),
        DeclareLaunchArgument("enable_final_approach", default_value="false"),
        DeclareLaunchArgument("speed_scale", default_value="1.0"),
        DeclareLaunchArgument("acceleration_scale", default_value="1.0"),
        DeclareLaunchArgument("r", default_value="0.100"),
        DeclareLaunchArgument("R", default_value="0.150"),
        DeclareLaunchArgument("r0", default_value="0.030"),
        DeclareLaunchArgument("delta1", default_value="0.025"),
        DeclareLaunchArgument("delta2", default_value="0.045"),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", plugins),
        gz, clock, rsp, spawn, controllers, moveit, vision, control,
    ])
