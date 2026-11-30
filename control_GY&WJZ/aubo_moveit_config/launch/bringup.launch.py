#!/usr/bin/env python3
# AUBO i16 仿真启动文件（身体）
# 启动：Gazebo(empty) + 时钟桥 + robot_state_publisher + 生成机器人 + 激活控制器
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_desc = get_package_share_directory("aubo_description")
    pkg_gz = get_package_share_directory("ros_gz_sim")

    urdf_path = os.path.join(pkg_desc, "urdf", "aubo_i16_control.urdf")
    with open(urdf_path) as f:
        urdf = f.read()

    gz_args = LaunchConfiguration("gz_args")

    # 1) Gazebo（empty 世界）
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gz, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    # 2) 时钟桥：Gazebo 仿真时间 -> ROS2 /clock
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    # 3) robot_state_publisher：发布 robot_description + TF
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": urdf, "publish_frequency": 50.0, "use_sim_time": True}
        ],
        output="screen",
    )

    # 4) 生成机器人到 Gazebo（等 3 秒让 gz 起来）
    spawn = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_aubo_i16",
                arguments=["-world", "empty", "-name", "aubo_i16", "-file", urdf_path],
                output="screen",
            )
        ],
    )

    # 5) 激活控制器（spawner 会等 controller_manager 就绪）
    controllers = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_trajectory_controller", "joint_state_broadcaster"],
                output="screen",
            )
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "gz_args", default_value="empty.sdf -r",
            description="gz sim 参数；无 GPU/WSL 无头请用 empty.sdf -r -s",
        ),
        gz_sim,
        clock_bridge,
        rsp,
        spawn,
        controllers,
    ])
