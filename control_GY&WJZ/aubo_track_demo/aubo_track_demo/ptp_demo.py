#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""定点到定点（PTP）演示 —— 稳健版。

与 aubo_description/scripts/move_demo.py 做同样的动作（A→B→A），但修掉了三个坑：
  1. 用 FollowJointTrajectory **action** 而不是 topic（该环境里 topic 上的单点轨迹可能被静默忽略）
  2. 等轨迹结束用 action 结果，而不是固定墙钟 sleep（仿真慢时 sleep 会把上一条轨迹打断）
  3. 每段结束后读 /joint_states，打印 cmd / act / err，能量化"到底到没到位"

可用参数：
  interface: action | topic   （默认 action；topic 用于对照验证原脚本的行为）
"""

import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = [
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
]


class PtpDemo(Node):

    def __init__(self):
        super().__init__("ptp_demo")
        gp = self.declare_parameter

        self.pose_a = [float(v) for v in gp("pose_a", [0.0] * 6).value]
        self.pose_b = [float(v) for v in gp("pose_b", [0.5, -1.0, 1.2, -1.5, 0.5, 0.0]).value]
        self.duration = float(gp("duration", 4.0).value)
        self.auto_timing = bool(gp("auto_timing", True).value)
        # 关节速度/加速度上限（URDF 官方值）；auto_timing 时按这个算最短时间
        self.vmax = [float(v) for v in
                     gp("joint_vmax", [3.107, 3.107, 4.660, 3.107, 3.107, 3.107]).value]
        self.amax = [float(v) for v in gp("joint_amax", [10.0] * 6).value]
        self.interface = str(gp("interface", "action").value)
        self.start_delay = float(gp("start_delay", 3.0).value)
        self.settle = float(gp("settle", 0.6).value)

        self.pos = None
        self.cb = ReentrantCallbackGroup()
        self.create_subscription(
            JointState, "/joint_states", self.on_js, 10, callback_group=self.cb)
        self.act = ActionClient(
            self, FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
            callback_group=self.cb)
        self.topic_pub = self.create_publisher(
            JointTrajectory, "/joint_trajectory_controller/joint_trajectory", 10)

    def on_js(self, msg):
        if set(JOINTS).issubset(set(msg.name)):
            self.pos = [float(msg.position[msg.name.index(j)]) for j in JOINTS]

    @staticmethod
    def _dur(s):
        return DurationMsg(sec=int(s), nanosec=int((s - int(s)) * 1e9))

    def _wait(self, fut, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        return fut.result() if fut.done() else None

    def _min_duration(self, target):
        """按关节速度/加速度上限算走完这段所需的最短时间（梯形速度曲线）。"""
        cur = self.pos if self.pos is not None else [0.0] * 6
        t_need = 0.0
        for i in range(6):
            d = abs(target[i] - cur[i])
            if d < 1e-6:
                continue
            v, a = self.vmax[i], self.amax[i]
            if d >= v * v / a:                 # 能加速到匀速
                t_i = d / v + v / a
            else:                              # 三角形曲线，到不了匀速
                t_i = 2.0 * math.sqrt(d / a)
            t_need = max(t_need, t_i)
        return max(t_need, 0.05)

    def _traj(self, target, duration=None):
        if duration is None:
            duration = self.duration
        t = JointTrajectory()
        t.joint_names = list(JOINTS)
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in target]
        p.time_from_start = self._dur(duration)
        t.points = [p]
        return t

    def _wait_joints(self, target, tol=0.02, timeout=6.0):
        """等关节真正到位（事件驱动，不再盲等固定时间）。"""
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            if self.pos is not None and \
                    max(abs(a - b) for a, b in zip(target, self.pos)) < tol:
                return True
            time.sleep(0.01)
        return False

    def move_to(self, target, label):
        if self.auto_timing:
            duration = self._min_duration(target)
        else:
            duration = self.duration
        self.get_logger().info(
            "→ %s 目标=%s  用时 %.2fs%s"
            % (label, [round(v, 2) for v in target], duration,
               "（按关节上限算的最短时间）" if self.auto_timing else ""))
        t0 = time.monotonic()

        if self.interface == "topic":
            self.topic_pub.publish(self._traj(target, duration))
            # topic 没有完成反馈，只能按名义时长等（墙钟，慢仿真下不准）
            time.sleep(duration + 1.0)
        else:
            if not self.act.wait_for_server(timeout_sec=10.0):
                self.get_logger().error("找不到 follow_joint_trajectory 动作服务器")
                return False
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = self._traj(target, duration)
            gh = self._wait(self.act.send_goal_async(goal), 10.0)
            if gh is None or not gh.accepted:
                self.get_logger().error("目标被拒绝")
                return False
            res = self._wait(gh.get_result_async(), duration * 40.0 + 60.0)
            if res is None:
                self.get_logger().error("等待轨迹结束超时")
                return False
            code = res.result.error_code
            if code != FollowJointTrajectory.Result.SUCCESSFUL:
                self.get_logger().warn("   JTC 返回码 = %d" % code)

        if self.pos is None:
            self.get_logger().warn("没有 /joint_states，无法核对")
            return True

        # 事件驱动：等关节真正到位再测量，不再盲等固定墙钟
        self._wait_joints(target)
        err = max(abs(a - b) for a, b in zip(target, self.pos))
        self.get_logger().info(
            "   实际=%s  最大误差=%.3f rad  (用时 %.1fs)"
            % ([round(v, 2) for v in self.pos], err, time.monotonic() - t0))
        if err > 0.05:
            self.get_logger().warn("   ★ 未到位（误差 > 0.05 rad）")
        return True

    def run(self):
        deadline = time.monotonic() + 60.0
        while rclpy.ok() and self.pos is None and time.monotonic() < deadline:
            time.sleep(0.2)
        if self.pos is None:
            self.get_logger().error("等不到 /joint_states，退出")
            return
        time.sleep(self.start_delay)

        self.get_logger().info(
            "ptp_demo: interface=%s duration=%.1fs" % (self.interface, self.duration))
        self.get_logger().info("初始实际=%s" % [round(v, 2) for v in self.pos])

        self.move_to(self.pose_a, "A 点")
        self.move_to(self.pose_b, "B 点")
        self.move_to(self.pose_a, "回到 A 点")
        self.get_logger().info("演示结束")


def main(args=None):
    rclpy.init(args=args)
    node = PtpDemo()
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
