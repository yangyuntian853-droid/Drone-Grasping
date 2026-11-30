#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""目标源：模拟"悬停无人机机腹中心"的真值位置。

两种运动模式（motion_mode）：
    static    固定点（用于单点验证）
    pendulum  单摆（与 vision 包的模型一致：pivot + 摆长 + 摆幅）
               theta(t) = A * sin(2*pi*t/T),  T = 2*pi*sqrt(L/g)
               p = pivot + L*(sin(theta), 0, -cos(theta))

对外接口：
    /target/truth   geometry_msgs/PoseStamped   （无延迟真值）
    TF base_link -> target_belly
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster

G = 9.81


class TargetSource(Node):

    def __init__(self):
        super().__init__("target_source")

        gp = self.declare_parameter
        self.motion_mode = str(gp("motion_mode", "static").value)
        self.point = [float(v) for v in gp("target_point", [0.55, 0.0, 0.52]).value]
        self.normal = [float(v) for v in gp("surface_normal", [-1.0, 0.0, 0.0]).value]

        # 单摆参数（默认令 theta=0 时正好落在 target_point 上）
        self.length = float(gp("pendulum_length", 0.8).value)
        self.amp_deg = float(gp("pendulum_amp_deg", 5.0).value)
        self.pivot = [float(v) for v in gp("pendulum_pivot", [0.0, 0.0, 0.0]).value]
        if abs(self.pivot[2]) < 1e-9:
            # 未显式给 pivot：由 target_point 反推，使 theta=0 落在目标点上
            self.pivot = [self.point[0], self.point[1], self.point[2] + self.length]

        self.period = 2.0 * math.pi * math.sqrt(self.length / G)
        self.amp = math.radians(self.amp_deg)

        self.frame_id = gp("frame_id", "base_link").value
        rate = float(gp("publish_rate", 50.0).value)

        self.pub = self.create_publisher(PoseStamped, "/target/truth", 10)
        self.marker_pub = self.create_publisher(Marker, "/target/marker", 10)
        self.tf_br = TransformBroadcaster(self)

        self.t0 = self.get_clock().now()
        self.timer = self.create_timer(1.0 / rate, self.tick)

        peak = self.amp * self.length * 2.0 * math.pi / self.period
        self.get_logger().info(
            "target_source: mode=%s  point=%s  L=%.2fm  amp=%.1fdeg  T=%.2fs  peak=%.2f m/s"
            % (self.motion_mode, self.point, self.length, self.amp_deg,
               self.period, peak))

    def _pos(self, t):
        if self.motion_mode != "pendulum" or self.amp < 1e-9:
            return (self.point[0], self.point[1], self.point[2])
        theta = self.amp * math.sin(2.0 * math.pi * t / self.period)
        x = self.pivot[0] + self.length * math.sin(theta)
        z = self.pivot[2] - self.length * math.cos(theta)
        return (x, self.pivot[1], z)

    def tick(self):
        now = self.get_clock().now()
        t = (now - self.t0).nanoseconds * 1e-9
        x, y, z = self._pos(t)

        msg = PoseStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.w = 1.0
        self.pub.publish(msg)

        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = self.frame_id
        tf.child_frame_id = "target_belly"
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.translation.z = z
        tf.transform.rotation.w = 1.0
        self.tf_br.sendTransform(tf)

        self._publish_marker(msg)

    def _publish_marker(self, pose):
        m = Marker()
        m.header.stamp = pose.header.stamp
        m.header.frame_id = self.frame_id
        m.ns = "target"
        m.id = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position = pose.pose.position
        m.pose.orientation.w = 1.0
        m.scale.x = 0.02
        m.scale.y = 1.0
        m.scale.z = 0.2
        m.color.r = 0.15
        m.color.g = 0.85
        m.color.b = 0.35
        m.color.a = 0.45
        self.marker_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = TargetSource()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
