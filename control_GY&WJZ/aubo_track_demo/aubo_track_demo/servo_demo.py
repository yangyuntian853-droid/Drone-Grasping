#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MoveIt Servo 最小验证：让末端沿某个方向以恒定速度走一小段。

流程：
  1. 等 servo_node 起来
  2. 调 /servo_node/start_servo
  3. 以 50 Hz 往 /servo_node/delta_twist_cmds 发 TwistStamped
  4. 到时间后发全零停住
  5. 用 TF 量末端实际走了多远，和"应走距离"对比

不关心轨迹平滑/避障，只回答一个问题：Servo 能不能驱动这个模型。
"""

import math
import time

import rclpy
import rclpy.time
import tf2_ros
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped
from std_srvs.srv import Trigger


class ServoDemo(Node):

    def __init__(self):
        super().__init__("servo_demo")
        gp = self.declare_parameter

        self.duration = float(gp("duration", 3.0).value)
        self.speed = float(gp("speed", 0.05).value)      # m/s
        axis = str(gp("axis", "x").value).lower()
        self.dir = {"x": (1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0),
                    "z": (0.0, 0.0, 1.0)}.get(axis, (1.0, 0.0, 0.0))
        self.frame = gp("command_frame", "base_link").value
        self.ee_frame = gp("ee_frame", "wrist3_Link").value
        self.start_delay = float(gp("start_delay", 4.0).value)
        self.publish_rate = float(gp("publish_rate", 50.0).value)
        self.call_start_service = bool(gp("call_start_service", False).value)

        self.twist_pub = self.create_publisher(
            TwistStamped, "/servo_node/delta_twist_cmds", 10)
        # 不要传自定义 callback_group：那个组没加进执行器，
        # 会导致 service_is_ready 永远是 False（服务明明在图里）
        self.start_cli = self.create_client(Trigger, "/servo_node/start_servo")

        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)

        self.status_seen = []

    def ee_xyz(self):
        try:
            t = self.tf.lookup_transform(self.frame, self.ee_frame,
                                         rclpy.time.Time())
        except Exception:               # noqa: BLE001
            return None
        tr = t.transform.translation
        return (tr.x, tr.y, tr.z)

    def _wait_future(self, fut, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def publish_twist(self, sign):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.twist.linear.x = sign * self.dir[0] * self.speed
        msg.twist.linear.y = sign * self.dir[1] * self.speed
        msg.twist.linear.z = sign * self.dir[2] * self.speed
        self.twist_pub.publish(msg)

    def _find_start_service(self):
        """在节点自己的图里找 servo 的启动服务（诊断用）。"""
        hits = []
        for name, types in self.get_service_names_and_types():
            if "servo" in name and ("start" in name or "Trigger" in " ".join(types)):
                hits.append("%s %s" % (name, types))
        return hits

    def _start_servo(self):
        """反复调用 start_servo，直到成功（绕开 wait_for_service 的等待问题）。"""
        endpoint = "/servo_node/start_servo"
        end = time.monotonic() + 120.0
        last_diag = 0.0
        attempt = 0
        while rclpy.ok() and time.monotonic() < end:
            attempt += 1
            ready = self.start_cli.service_is_ready()
            fut = self.start_cli.call_async(Trigger.Request())
            res = self._wait_future(fut, 2.0)
            if res is not None:
                self.get_logger().info("  （第 %d 次调用成功）" % attempt)
                return res
            now = time.monotonic()
            if now - last_diag > 5.0:
                last_diag = now
                self.get_logger().info(
                    "  第 %d 次：service_is_ready=%s，图里找到的 servo 服务=%s"
                    % (attempt, ready, self._find_start_service()))
            time.sleep(0.5)
        return None

    def run(self):
        self.get_logger().info("等待 servo_node ...")
        if self.call_start_service:
            res = self._start_servo()
            if res is None:
                self.get_logger().error("✗ 120 秒内无法调用 /servo_node/start_servo")
                return
            self.get_logger().info("start_servo: success=%s msg=%s"
                                   % (res.success, res.message))
            if not res.success:
                self.get_logger().error("✗ Servo 拒绝启动：%s" % res.message)
                return
        else:
            # 由 launch 里的独立进程调用 start_servo（本进程匹配不上该服务）
            self.get_logger().info("start_servo 由外部进程调用，等待 8 秒 ...")
            time.sleep(8.0)

        time.sleep(self.start_delay)
        p0 = self.ee_xyz()
        if p0 is None:
            self.get_logger().error("✗ 读不到末端位姿 (%s -> %s)"
                                    % (self.frame, self.ee_frame))
            return
        self.get_logger().info("起点 xyz=(%.4f, %.4f, %.4f)" % p0)
        self.get_logger().info(
            "发送速度指令: %s 方向 %.3f m/s, 持续 %.1f s" % (self.dir, self.speed, self.duration))

        period = 1.0 / self.publish_rate
        t_end = time.monotonic() + self.duration
        count = 0
        while rclpy.ok() and time.monotonic() < t_end:
            start = time.monotonic()
            self.publish_twist(+1.0)
            count += 1
            sleep = period - (time.monotonic() - start)
            if sleep > 0:
                time.sleep(sleep)

        # 停住：连续发 20 次零
        for _ in range(20):
            self.publish_twist(0.0)
            time.sleep(period)
        time.sleep(0.5)

        p1 = self.ee_xyz()
        if p1 is None:
            self.get_logger().error("✗ 读不到结束位姿")
            return

        dist = math.dist(p0, p1)
        expect = self.speed * self.duration
        self.get_logger().info("终点 xyz=(%.4f, %.4f, %.4f)" % p1)
        self.get_logger().info(
            "实际位移 = %.1f mm，理论 = %.1f mm，指令发送 %d 条"
            % (dist * 1000.0, expect * 1000.0, count))

        if dist < 0.005:
            self.get_logger().error("✗ 末端几乎没动 —— Servo 没有驱动成功")
        elif dist < 0.4 * expect:
            self.get_logger().warn("△ 动了，但只到位 %.0f%%（可能被限速/碰撞拦住）"
                                   % (100.0 * dist / expect))
        else:
            self.get_logger().info("✓ Servo 驱动正常")


def main(args=None):
    rclpy.init(args=args)
    node = ServoDemo()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    import threading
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
