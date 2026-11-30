#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
定点到定点（Point to Point）演示节点
====================================
让 AUBO i16 的 6 个关节在两组角度之间来回运动，
也就是末端从一个"点"移动到另一个"点"。

运行前提：Gazebo 里已 spawn 带控制器的机器人，且控制器已启动。
运行方式：
    python3 move_demo.py
"""

import rclpy                              # ROS2 的 Python 库
from rclpy.node import Node               # 节点基类
from trajectory_msgs.msg import JointTrajectory      # 关节轨迹消息
from trajectory_msgs.msg import JointTrajectoryPoint # 轨迹里的一个"点"
import time                               # 延时用


class MoveDemo(Node):
    """发布关节轨迹，让机械臂做定点运动。"""

    def __init__(self):
        super().__init__("move_demo")     # 节点名字叫 move_demo

        # 创建一个发布者：往"关节轨迹控制器"的话题发消息
        # 话题名固定是 /joint_trajectory_controller/joint_trajectory
        self.pub = self.create_publisher(
            JointTrajectory,
            "/joint_trajectory_controller/joint_trajectory",
            10)

        # 关节顺序必须和控制器 YAML 里的 joints 顺序一致
        self.joint_names = [
            "shoulder_joint",
            "upperArm_joint",
            "foreArm_joint",
            "wrist1_joint",
            "wrist2_joint",
            "wrist3_joint",
        ]

    def move_to(self, positions, seconds=3.0):
        """把机械臂移动到 positions（6 个关节角度，单位弧度）。"""
        traj = JointTrajectory()               # 新建一条轨迹
        traj.joint_names = self.joint_names    # 说明这条轨迹管哪 6 个关节

        point = JointTrajectoryPoint()         # 轨迹上的一个"点"
        point.positions = [float(p) for p in positions]  # 这个点对应的 6 个角度
        point.time_from_start.sec = int(seconds)         # 用几秒走到这个点

        traj.points = [point]                  # 这条轨迹只有这一个点（= 直接定点）
        self.pub.publish(traj)                 # 发布出去
        self.get_logger().info(f"已发送目标: {positions}")
        time.sleep(seconds + 0.5)              # 等它走完，再执行下一步


def main():
    rclpy.init()                              # 初始化 ROS2
    node = MoveDemo()                         # 创建节点

    # 两个"点"：A 是初始姿态，B 是折起来的姿态（单位：弧度）
    A = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]        # 点 A：全 0，手臂竖直
    B = [0.5, -1.0, 1.2, -1.5, 0.5, 0.0]      # 点 B：手臂折向一侧

    node.get_logger().info("→ 移动到 A 点")
    node.move_to(A, seconds=2.0)

    node.get_logger().info("→ 移动到 B 点")
    node.move_to(B, seconds=4.0)

    node.get_logger().info("→ 回到 A 点")
    node.move_to(A, seconds=4.0)

    node.get_logger().info("演示结束")
    node.destroy_node()                       # 销毁节点
    rclpy.shutdown()                          # 关闭 ROS2


if __name__ == "__main__":
    main()
