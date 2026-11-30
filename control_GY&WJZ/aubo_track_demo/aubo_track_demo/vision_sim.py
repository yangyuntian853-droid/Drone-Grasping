#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""视觉仿真：把"无延迟真值"变成"带延迟 + 带噪声的测量"。

作用：在还没接真实视觉算法之前，先把 0.1s 延迟和噪声这两个坑
原样埋进控制回路里，让上层控制器从第一天起就必须面对它们。

输入：/target/truth   PoseStamped
输出：/vision/target_pose  PoseStamped   （延迟 latency 秒 + 高斯噪声）
"""

import math
from collections import deque

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


class VisionSim(Node):

    def __init__(self):
        super().__init__("vision_sim")

        gp = self.declare_parameter
        self.latency = float(gp("latency", 0.10).value)
        self.noise_std = float(gp("noise_std", 0.0010).value)
        rate = float(gp("publish_rate", 30.0).value)
        self.frame_id = gp("frame_id", "base_link").value

        self.buffer = deque(maxlen=400)
        self.rng_state = 12345

        self.sub = self.create_subscription(
            PoseStamped, "/target/truth", self.on_truth, 10)
        self.pub = self.create_publisher(PoseStamped, "/vision/target_pose", 10)
        self.timer = self.create_timer(1.0 / rate, self.tick)

        self.get_logger().info(
            "vision_sim: latency=%.3fs, noise_std=%.4fm" % (self.latency, self.noise_std))

    def on_truth(self, msg):
        self.buffer.append((msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                            msg.pose.position.x,
                            msg.pose.position.y,
                            msg.pose.position.z))

    def _gauss(self):
        # Box-Muller，避免依赖 numpy
        u1 = (self.rng_state % 1000000) / 1000000.0 + 1e-9
        self.rng_state = (self.rng_state * 1103515245 + 12345) % (2 ** 31)
        u2 = (self.rng_state % 1000000) / 1000000.0
        return math.sqrt(-2.0 * math.log(u1)) * math.cos(2.0 * math.pi * u2)

    def tick(self):
        if len(self.buffer) < 2:
            return

        now = self.get_clock().now()
        target_ns = now.nanoseconds - int(self.latency * 1e9)

        # 取缓冲里最接近 target_ns 的一帧（相当于 0.1s 前的测量）
        best = min(self.buffer, key=lambda it: abs(it[0] - target_ns))

        p = [best[1], best[2], best[3]]
        if self.noise_std > 0.0:
            p[0] += self.noise_std * self._gauss()
            p[1] += self.noise_std * self._gauss()
            p[2] += self.noise_std * self._gauss()

        msg = PoseStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = float(p[0])
        msg.pose.position.y = float(p[1])
        msg.pose.position.z = float(p[2])
        msg.pose.orientation.w = 1.0
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = VisionSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
