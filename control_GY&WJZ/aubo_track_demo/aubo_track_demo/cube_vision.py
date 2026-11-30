#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""解析相机（vision 替身）：把 Gazebo 里的目标位置变成"视觉估计"。

B 方案：不做真实渲染，用几何测量代替成像。
    Gazebo 真值（启动时用 `gz topic` 读一次）
      -> 高斯噪声
      -> 固定延迟（按捕获时间排队，模拟曝光+传输+检测）
      -> 30 Hz 发布 PoseWithCovarianceStamped 到 /vision/target

为什么用 gz topic 而不是 tf 桥接：
    ros_gz_bridge 把 Pose_V 转成 tf2_msgs/TFMessage 时 **child_frame_id 是空的**，
    拿不到实体名。所以这里直接解析 gz 的文本输出。

★ 控制节点只能订阅 /vision/target，不允许读 Gazebo 真值。
"""

import collections
import random
import re
import subprocess

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseWithCovarianceStamped

POSE_RE = re.compile(
    r'name:\s*"([^"]+)"[^}]*?position\s*\{\s*x:\s*([-\d.eE+]+)\s*y:\s*([-\d.eE+]+)'
    r'\s*z:\s*([-\d.eE+]+)\s*\}', re.S)


def read_entity_pose(entity, timeout=8.0):
    """从模型 SDF 文件里读出物体在世界系的位置。

    真实系统里这一步是"检测"；仿真里我们用模型定义代替成像，
    但**控制节点完全不接触这个文件**，它只吃本节点发布的话题。
    """
    import os
    import xml.etree.ElementTree as ET

    path = os.environ.get("AUBO_TARGET_SDF", "")
    if not path or not os.path.exists(path):
        return None
    try:
        root = ET.parse(path).getroot()
        model = root.find("model") if root.tag == "sdf" else root
        pose = model.find("pose")
        if pose is None:
            return (0.0, 0.0, 0.0)
        vals = [float(v) for v in pose.text.split()]
        return (vals[0], vals[1], vals[2])
    except Exception:               # noqa: BLE001
        return None


class CubeVision(Node):

    def __init__(self):
        super().__init__("cube_vision")
        gp = self.declare_parameter

        self.entity = str(gp("entity", "target_cube").value)
        self.rate = float(gp("rate", 30.0).value)
        self.noise_m = float(gp("noise_mm", 2.0).value) * 1e-3
        self.latency = float(gp("latency_ms", 100.0).value) * 1e-3
        self.seed = int(gp("seed", 7).value)

        self.rng = random.Random(self.seed)
        self.truth = None
        self.pending = collections.deque()
        self.published = 0

        self.pub = self.create_publisher(
            PoseWithCovarianceStamped, "/vision/target", 10)
        self.create_timer(1.0 / self.rate, self.tick)
        self.create_timer(3.0, self.acquire)

    def acquire(self):
        if self.truth is not None:
            return
        p = read_entity_pose(self.entity)
        if p is None:
            return
        self.truth = p
        self.get_logger().info(
            "相机已锁定 %s：真值 (%.4f, %.4f, %.4f)" % (self.entity, *p))

    def tick(self):
        if self.truth is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        z = self.noise_m
        x = self.truth[0] + self.rng.gauss(0.0, z)
        y = self.truth[1] + self.rng.gauss(0.0, z)
        zz = self.truth[2] + self.rng.gauss(0.0, z)
        self.pending.append((now, x, y, zz))

        out = None
        while self.pending and (now - self.pending[0][0]) >= self.latency:
            out = self.pending.popleft()
        if out is None:
            return

        cap, px, py, pz = out
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "base_link"
        msg.header.stamp.sec = int(cap)
        msg.header.stamp.nanosec = int((cap - int(cap)) * 1e9)
        msg.pose.pose.position.x = px
        msg.pose.pose.position.y = py
        msg.pose.pose.position.z = pz
        msg.pose.pose.orientation.w = 1.0
        cov = [0.0] * 36
        cov[0] = self.noise_m ** 2
        cov[7] = self.noise_m ** 2
        cov[14] = self.noise_m ** 2
        msg.pose.covariance = cov
        self.pub.publish(msg)
        self.published += 1
        if self.published == 1:
            self.get_logger().info(
                "开始发布 /vision/target，首帧 p=(%.4f, %.4f, %.4f)" % (px, py, pz))


def main(args=None):
    rclpy.init(args=args)
    node = CubeVision()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
