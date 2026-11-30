#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""摆动目标的解析相机（视觉替身）：把摆球位置变成带噪声与延迟的视觉观测。

===============================================================================
为什么需要它
===============================================================================
真视觉闭环要求"控制端只看视觉"。仿真里没有真相机，于是用解析相机代替成像：
它知道摆在哪里，但只按相机的方式输出——加噪声、加延迟、固定帧率，
并把**采集时刻**写进时间戳。

这条链与 cube_vision 相同，区别只是目标在动：

    解析单摆真值 → 高斯噪声 → 固定延迟排队 → 30 Hz 发布 /vision/target

===============================================================================
为什么用"延迟队列"而不是 sleep
===============================================================================
观测必须在采集时刻打时间戳，却延迟 100 ms 才发出。若简单 sleep 再发，
时间戳会变成"发出时刻"，控制端的延迟补偿就失效了。这里用队列：
入队时记下采集时刻，出队时把那个采集时刻写进 header.stamp。

===============================================================================
import 说明
===============================================================================
  collections.deque   先进先出的延迟缓冲
  math                算单摆周期 T = 2π√(L/g)
  random              高斯噪声（固定种子，保证实验可复现）
  rclpy               ROS 2 Python 客户端
  PoseWithCovarianceStamped
                      发布的消息；协方差填 σ²，控制端据此算预测不确定度
"""

import collections
import math
import random

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseWithCovarianceStamped

G = 9.81


class SwingVision(Node):

    def __init__(self):
        super().__init__("swing_vision")
        gp = self.declare_parameter

        self.pivot = [float(v) for v in gp("pivot", [0.59, 0.0, 1.15]).value]
        self.length = float(gp("length", 0.65).value)
        self.amp = math.radians(float(gp("amp_deg", 5.0).value))
        self.rate = float(gp("rate", 30.0).value)
        self.noise_m = float(gp("noise_mm", 2.0).value) * 1e-3
        self.latency = float(gp("latency_ms", 100.0).value) * 1e-3
        self.seed = int(gp("seed", 7).value)

        self.period = 2.0 * math.pi * math.sqrt(self.length / G)
        self.rng = random.Random(self.seed)
        self.pending = collections.deque()
        self.t0 = None
        self.published = 0

        self.pub = self.create_publisher(
            PoseWithCovarianceStamped, "/vision/target", 10)
        self.create_timer(1.0 / self.rate, self.tick)

    def truth(self, t):
        theta = self.amp * math.sin(2.0 * math.pi * t / self.period)
        return (self.pivot[0] + self.length * math.sin(theta),
                self.pivot[1],
                self.pivot[2] - self.length * math.cos(theta))

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        tx, ty, tz = self.truth(now - self.t0)
        z = self.noise_m
        self.pending.append((now,
                             tx + self.rng.gauss(0.0, z),
                             ty + self.rng.gauss(0.0, z),
                             tz + self.rng.gauss(0.0, z)))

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
        cov[0] = cov[7] = cov[14] = self.noise_m ** 2
        msg.pose.covariance = cov
        self.pub.publish(msg)
        self.published += 1
        if self.published == 1:
            self.get_logger().info(
                "摆动视觉已启动：摆长 %.2fm 摆幅 %.1f° 周期 %.2fs，观测 %.0f Hz / 延迟 %.0f ms"
                % (self.length, math.degrees(self.amp), self.period,
                   self.rate, self.latency * 1000))


def main(args=None):
    rclpy.init(args=args)
    node = SwingVision()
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
