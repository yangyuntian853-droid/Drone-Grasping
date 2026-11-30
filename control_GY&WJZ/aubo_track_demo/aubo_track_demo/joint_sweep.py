#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""极简验证：模型放进 Gazebo 后，让 6 个关节逐个动一下，并对比「指令 vs 实际」。

目的：把「模型 + 控制器到底跟不跟指令」这件事单独隔离出来，
不掺任何接近、判据、视觉逻辑。

对每个关节：
    1. 记录当前 6 个关节角
    2. 只让第 i 个关节 +delta（默认 0.30 rad），用 duration（默认 1.5 仿真秒）走完
    3. 等轨迹结束，读实际关节角，算残差
    4. 打印一行：cmd / act / err / 实际耗时 / JTC 返回码

最后打印一张汇总表，并给出「是否跟得上」的结论。
"""

import threading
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


class JointSweep(Node):

    def __init__(self):
        super().__init__("joint_sweep")
        self.delta = float(self.declare_parameter("delta", 0.30).value)
        self.duration = float(self.declare_parameter("duration", 1.5).value)
        self.settle = float(self.declare_parameter("settle", 1.0).value)
        self.start_delay = float(self.declare_parameter("start_delay", 3.0).value)

        self.pos = None
        self.cb = ReentrantCallbackGroup()
        self.create_subscription(
            JointState, "/joint_states", self.on_js, 10, callback_group=self.cb)
        self.client = ActionClient(
            self, FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
            callback_group=self.cb)

    def on_js(self, msg):
        if not set(JOINTS).issubset(set(msg.name)):
            return
        self.pos = [float(msg.position[msg.name.index(j)]) for j in JOINTS]

    def _wait_future(self, fut, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            time.sleep(0.005)
        if not fut.done():
            return None
        try:
            return fut.result()
        except Exception:               # noqa: BLE001
            return None

    @staticmethod
    def _dur(seconds):
        sec = int(seconds)
        return DurationMsg(sec=sec, nanosec=int((seconds - sec) * 1e9))

    def _wait_joints(self, target, tol=0.02, timeout=6.0):
        """事件驱动：等关节真正到位，替代固定 sleep。"""
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            if self.pos is not None and \
                    max(abs(a - b) for a, b in zip(target, self.pos)) < tol:
                return True
            time.sleep(0.01)
        return False

    def send(self, target):
        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in target]
        pt.time_from_start = self._dur(self.duration)
        traj.points = [pt]

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj

        if not self.client.wait_for_server(timeout_sec=10.0):
            return None, None, None

        t_sim0 = self.get_clock().now()
        gh = self._wait_future(self.client.send_goal_async(goal), 10.0)
        if gh is None or not gh.accepted:
            return None, None, None
        res = self._wait_future(gh.get_result_async(), 120.0)
        t_sim1 = self.get_clock().now()

        elapsed = (t_sim1 - t_sim0).nanoseconds * 1e-9
        code = res.result.error_code if res is not None else None
        return True, code, elapsed

    def run(self):
        self.get_logger().info(
            "joint_sweep: delta=%.2f rad, duration=%.1fs, settle=%.1fs"
            % (self.delta, self.duration, self.settle))

        # 等服务就绪
        deadline = time.monotonic() + 120.0
        while rclpy.ok() and time.monotonic() < deadline:
            if self.pos is not None and self.client.server_is_ready():
                break
            time.sleep(0.2)
        if self.pos is None:
            self.get_logger().error("no /joint_states, abort")
            return

        time.sleep(self.start_delay)
        base = list(self.pos)
        self.get_logger().info(
            "initial joints = %s" % [round(v, 3) for v in base])

        rows = []
        target = list(base)
        for i, name in enumerate(JOINTS):
            target[i] = base[i] + self.delta
            ok, code, elapsed = self.send(target)
            if ok is None:
                self.get_logger().error("%s: send failed" % name)
                rows.append((name, None, None, None, None))
                continue
            self._wait_joints(target)
            act = list(self.pos) if self.pos is not None else [0.0] * 6
            err = act[i] - target[i]
            rows.append((name, target[i], act[i], err, elapsed))
            self.get_logger().info(
                "%-14s cmd=%+.3f act=%+.3f err=%+.3f rad (%.0f%%) "
                "| elapsed=%.2fs of %.2fs | jtc_code=%s"
                % (name, target[i], act[i], err,
                   100.0 * (act[i] - base[i]) / self.delta,
                   elapsed, self.duration, str(code)))
            # 下一次以当前实际为基准，避免误差累积
            base = list(act)
            target = list(act)

        # 汇总
        self.get_logger().info("================ SUMMARY ================")
        bad = 0
        for name, c, a, e, el in rows:
            if e is None:
                self.get_logger().info("%-14s  (failed)" % name)
                continue
            flag = "OK" if abs(e) < 0.05 else "MISS"
            if abs(e) >= 0.05:
                bad += 1
            self.get_logger().info(
                "%-14s  cmd=%+.3f  act=%+.3f  err=%+.3f  %s" % (name, c, a, e, flag))
        self.get_logger().info(
            "=========================================")
        if bad == 0:
            self.get_logger().info("RESULT: all joints track the command. ")
        else:
            self.get_logger().info(
                "RESULT: %d/6 joints FAILED to reach the commanded position." % bad)


def main(args=None):
    rclpy.init(args=args)
    node = JointSweep()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    t = threading.Thread(target=node.run, daemon=True)
    t.start()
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
