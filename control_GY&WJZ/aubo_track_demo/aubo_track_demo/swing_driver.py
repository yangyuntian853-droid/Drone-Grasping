#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""摆动目标驱动器：用 set_pose 把 Gazebo 里的目标摆起来。

为什么不用物理摆：本环境 gz-sim 8 的 revolute-to-world / kinematic 悬点都
没能让摆球动起来（见 README），而脚本驱动能保证轨迹和 vision 的等效单摆
**严格一致**，也方便以后按需叠加扰动。

单摆模型（与 vision/capture_sim 一致）：
    T   = 2π√(L/g)
    θ(t) = A·sin(2πt/T)
    p   = pivot + L·(sin θ, 0, −cos θ)

输出：以 freq 频率调用 /world/empty/set_pose（经 ros_gz_bridge 桥接）。
"""

import math
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from ros_gz_interfaces.srv import SetEntityPose

G = 9.81


class SwingDriver(Node):

    def __init__(self):
        super().__init__("swing_driver")
        gp = self.declare_parameter

        self.entity = str(gp("entity", "swing_target").value)
        self.pivot = [float(v) for v in gp("pivot", [0.45, 0.0, 1.15]).value]
        self.length = float(gp("length", 0.65).value)
        self.amp = math.radians(float(gp("amp_deg", 5.0).value))
        self.freq = float(gp("freq", 30.0).value)
        self.rotate = bool(gp("rotate_with_rod", True).value)

        self.period = 2.0 * math.pi * math.sqrt(self.length / G)
        self.cli = self.create_client(SetEntityPose, "/world/empty/set_pose")
        self.sent = 0
        self.replied = 0

    def pose_at(self, t):
        theta = self.amp * math.sin(2.0 * math.pi * t / self.period)
        x = self.pivot[0] + self.length * math.sin(theta)
        z = self.pivot[2] - self.length * math.cos(theta)
        return x, self.pivot[1], z, theta

    def run(self):
        if not self.cli.wait_for_service(timeout_sec=60.0):
            self.get_logger().error("等不到 /world/empty/set_pose（桥接没起？）")
            return

        self.get_logger().info(
            "驱动 %s：摆长 %.2fm 摆幅 %.1f° 周期 %.2fs，频率 %.0f Hz"
            % (self.entity, self.length, math.degrees(self.amp),
               self.period, self.freq))

        dt = 1.0 / self.freq
        t0 = time.monotonic()
        last_log = 0.0
        while rclpy.ok():
            tick = time.monotonic()
            t = tick - t0
            x, y, z, theta = self.pose_at(t)

            req = SetEntityPose.Request()
            req.entity.name = self.entity
            req.pose.position.x = float(x)
            req.pose.position.y = float(y)
            req.pose.position.z = float(z)
            if self.rotate:
                # 让方块跟着摆杆一起转过 θ（绕 y 轴）
                req.pose.orientation.x = 0.0
                req.pose.orientation.y = float(-math.sin(theta / 2.0))
                req.pose.orientation.z = 0.0
                req.pose.orientation.w = float(math.cos(theta / 2.0))
            else:
                req.pose.orientation.w = 1.0

            fut = self.cli.call_async(req)
            self.sent += 1
            fut.add_done_callback(self._done)

            now = time.monotonic()
            if now - last_log > 5.0:
                last_log = now
                self.get_logger().info(
                    "  t=%.1fs  摆球=(%.3f, %.3f, %.3f)  已发=%d  回包=%d"
                    % (t, x, y, z, self.sent, self.replied))

            sleep = dt - (time.monotonic() - tick)
            if sleep > 0:
                time.sleep(sleep)

    def _done(self, fut):
        try:
            if fut.result() is not None:
                self.replied += 1
        except Exception:               # noqa: BLE001
            pass


def main(args=None):
    rclpy.init(args=args)
    node = SwingDriver()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    threading.Thread(target=node.run, daemon=True).start()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
