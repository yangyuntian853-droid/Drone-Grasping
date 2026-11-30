#!/usr/bin/env python3
# AUBO i16 MoveIt 运动规划启动文件（大脑）
# 启动：move_group（运动规划核心）。仿真侧（Gazebo/控制器）由 bringup.launch.py 负责。
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # 用 package 路径读 URDF（跨机器可移植，不写死 /home/xxx）
    urdf_path = os.path.join(
        get_package_share_directory("aubo_description"),
        "urdf", "aubo_i16_control.urdf",
    )
    with open(urdf_path) as f:
        urdf = f.read()

    # 从本包加载 SRDF / 运动学 / 关节限位等 MoveIt 配置（URDF 单独注入）
    # 只用 OMPL 规划管线（PTP 另见 pilz 示例）
    moveit_config = (
        MoveItConfigsBuilder("aubo_i16", package_name="aubo_moveit_config")
        .planning_pipelines(pipelines=["ompl"], load_all=False)
        .to_moveit_configs()
    )
    moveit_config.robot_description = {"robot_description": urdf}

    params = moveit_config.to_dict()
    params["use_sim_time"] = True

    return LaunchDescription([
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            name="move_group",
            output="screen",
            parameters=[params],
        ),
    ])
