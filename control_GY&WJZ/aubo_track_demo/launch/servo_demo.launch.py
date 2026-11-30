#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MoveIt Servo 最小验证启动。

起：Gazebo + 机器人 + 控制器 + move_group + servo_node + servo_demo
servo_demo 会在一条直线上用恒定速度推末端 3 秒，然后量实际位移。

    ros2 launch aubo_track_demo servo_demo.launch.py
    ros2 launch aubo_track_demo servo_demo.launch.py gz_args:="empty.sdf -r -s"
"""

import os

import yaml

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
    src = os.path.join(desc_pkg, "urdf", "aubo_i16_control.urdf")
    ctrl = os.path.join(desc_pkg, "config", "aubo_controllers.yaml")
    with open(src) as f:
        text = f.read()
    text = text.replace(
        "package://aubo_description/config/aubo_controllers.yaml", ctrl)
    text = text.replace("package://aubo_description/", desc_pkg + "/")
    dst = "/tmp/aubo_servo_demo.urdf"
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
    pkg = get_package_share_directory("aubo_track_demo")
    desc_pkg = get_package_share_directory("aubo_description")
    moveit_pkg = get_package_share_directory("aubo_moveit_config")
    gz_pkg = get_package_share_directory("ros_gz_sim")

    gz_args = LaunchConfiguration("gz_args")
    axis = LaunchConfiguration("axis")
    speed = LaunchConfiguration("speed")
    speed_m = ParameterValue(speed, value_type=float)

    # Servo 的参数是**平铺**字典，必须作为 launch 参数传入，
    # 不能直接把文件当 --params-file（那样要求 <节点名>: ros__parameters: 结构）
    with open(os.path.join(pkg, "config", "servo_aubo.yaml")) as f:
        servo_params = yaml.safe_load(f)

    urdf_path = _patched_urdf(desc_pkg)
    with open(urdf_path) as f:
        urdf_text = f.read()

    # 给 MoveIt/Servo 用的必须是原始 package:// 版本：
    # MoveIt 的资源加载器不认裸绝对路径（会报 "No host part in the URL"）
    with open(os.path.join(desc_pkg, "urdf", "aubo_i16_control.urdf")) as f:
        urdf_plain = f.read()

    # Servo 还需要 SRDF / 运动学 / 关节限位，否则会报
    # "Could not find parameter robot_description_semantic" 然后崩溃
    with open(os.path.join(moveit_pkg, "config", "aubo_i16.srdf")) as f:
        srdf_text = f.read()
    with open(os.path.join(moveit_pkg, "config", "kinematics.yaml")) as f:
        kinematics = yaml.safe_load(f)
    with open(os.path.join(moveit_pkg, "config", "joint_limits.yaml")) as f:
        joint_limits = yaml.safe_load(f)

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

    servo = TimerAction(period=12.0, actions=[
        Node(
            package="moveit_servo",
            executable="servo_node",
            name="servo_node",
            output="screen",
            parameters=[
                servo_params,
                {"use_sim_time": True},
                {"robot_description": urdf_plain},
                {"robot_description_semantic": srdf_text},
                {"robot_description_kinematics": kinematics},
                {"joint_limits": joint_limits},
            ],
        )
    ])

    # 用独立进程配置 Servo：
    #   1) switch_command_type = TWIST(1)   —— 实测这条一定成功
    #   2) start_servo                      —— CLI 调它偶尔报 context invalid，忽略失败
    start_servo = TimerAction(period=18.0, actions=[
        ExecuteProcess(
            cmd=["bash", "-c",
                 "for i in $(seq 1 20); do "
                 "ros2 service call /servo_node/switch_command_type "
                 "moveit_msgs/srv/ServoCommandType '{command_type: 1}' "
                 ">/dev/null 2>&1 && echo '[servo] command_type=TWIST' && break; sleep 2; done; "
                 "ros2 service call /servo_node/start_servo std_srvs/srv/Trigger "
                 ">/dev/null 2>&1 && echo '[servo] started' || echo '[servo] start_servo 调用失败（忽略）'"],
            output="screen",
        )
    ])

    demo = TimerAction(period=30.0, actions=[
        Node(
            package="aubo_track_demo",
            executable="servo_demo",
            name="servo_demo",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "axis": ParameterValue(axis, value_type=str),
                "speed": speed_m,
                "duration": 3.0,
                "command_frame": "base_link",
                "ee_frame": "wrist3_Link",
                "start_delay": 4.0,
                "publish_rate": 50.0,
                "call_start_service": False,
            }],
        )
    ])

    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value=_world_path() + " -r",
                              description="WSL 无 GUI 用 'empty.sdf -r -s'"),
        DeclareLaunchArgument("axis", default_value="x",
                              description="推的方向：x / y / z"),
        DeclareLaunchArgument("speed", default_value="0.05",
                              description="末端线速度 m/s"),
        SetEnvironmentVariable('GZ_PARTITION', GZ_PARTITION),
        gz_sim,
        clock_bridge,
        rsp,
        spawn_robot,
        controllers,
        moveit,
        servo,
        start_servo,
        demo,
    ])
