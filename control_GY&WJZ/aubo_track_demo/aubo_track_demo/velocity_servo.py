#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""自建速度流伺服（v1）—— 不依赖 MoveIt Servo。

原理：
    每个控制周期：
      1. 读当前关节角 q（实测）
      2. 由"目标笛卡尔点"求逆解 q_target = IK(p_target)
      3. 差分当速度：q̇ = (q_target − q) / Δt，再限幅
      4. q_cmd = q + q̇·Δt  →  发单点 JointTrajectory 给 JTC

    这就是"位置流伺服"，数学上等价于速度流，但不需要自己写雅可比。

安全项（v1 版）：
    - 关节速度限幅（按官方 v_max）
    - IK 失败时保持不动（不前进）
    - 关节限位钳制
    - 每周期锚定"实测 q"，不用累加器（防漂移）

演示：末端在 y–z 平面走圆周，末端朝向固定（工具 z 轴朝下）。
"""

import math
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from aubo_track_demo.geometry_utils import norm, sub, tool_orientation

JOINTS = [
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
]


class VelocityServo(Node):

    def __init__(self):
        super().__init__("velocity_servo")
        gp = self.declare_parameter

        # 圆周参数
        self.center = [float(v) for v in gp("center", [0.45, 0.0, 0.50]).value]
        self.radius = float(gp("radius", 0.08).value)
        self.speed = float(gp("speed", 0.06).value)        # 线速度 m/s
        self.duration = float(gp("duration", 12.0).value)  # 跑多久

        self.control_rate = float(gp("control_rate", 25.0).value)
        self.base_frame = gp("base_frame", "base_link").value
        self.ee_link = gp("ee_link", "wrist3_Link").value
        self.group = gp("group_name", "aubo_arm").value
        self.q_tool = tool_orientation(
            tuple(float(v) for v in gp("tool_z_dir", [0.0, 0.0, -1.0]).value))
        self.vmax = [float(v) for v in
                     gp("joint_vmax", [3.107, 3.107, 4.660, 3.107, 3.107, 3.107]).value]
        self.amax = [float(v) for v in gp("joint_amax", [10.0] * 6).value]
        self.jlimit = float(gp("joint_limit", 6.28).value)
        # 测量降频：每 N 个周期测一次末端误差（FK 服务调用约 200ms，太频繁会拖慢控制环）
        self.fk_every = int(gp("fk_every", 5).value)
        self.ik_timeout_ns = int(gp("ik_timeout_ms", 20.0).value * 1e6)
        # 前馈：目标按 t+lead 预判，补偿控制环的实际滞后
        self.lead = float(gp("lead", 0.35).value)

        self.pos = None
        self.cb = ReentrantCallbackGroup()
        self.create_subscription(JointState, "/joint_states", self.on_js, 10,
                                 callback_group=self.cb)
        self.ik = self.create_client(GetPositionIK, "/compute_ik", callback_group=self.cb)
        self.fk = self.create_client(GetPositionFK, "/compute_fk", callback_group=self.cb)
        self.act = ActionClient(
            self, FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
            callback_group=self.cb)
        self.errors = []

    def on_js(self, msg):
        if set(JOINTS).issubset(set(msg.name)):
            self.pos = [float(msg.position[msg.name.index(j)]) for j in JOINTS]

    @staticmethod
    def _dur(s):
        return DurationMsg(sec=int(s), nanosec=int((s - int(s)) * 1e9))

    def _wait(self, fut, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < end:
            time.sleep(0.002)
        return fut.result() if fut.done() else None

    def _ik(self, p, seed):
        req = GetPositionIK.Request()
        ir = req.ik_request
        ir.group_name = self.group
        ir.ik_link_name = self.ee_link
        ir.pose_stamped.header.frame_id = self.base_frame
        ir.pose_stamped.header.stamp = self.get_clock().now().to_msg()
        ir.pose_stamped.pose.position.x = float(p[0])
        ir.pose_stamped.pose.position.y = float(p[1])
        ir.pose_stamped.pose.position.z = float(p[2])
        (ir.pose_stamped.pose.orientation.x, ir.pose_stamped.pose.orientation.y,
         ir.pose_stamped.pose.orientation.z, ir.pose_stamped.pose.orientation.w) = self.q_tool
        ir.avoid_collisions = False
        ir.robot_state.joint_state.name = list(JOINTS)
        ir.robot_state.joint_state.position = [float(v) for v in seed]
        # 关键：默认 TRAC_IK 超时 0.1s，会把控制环拖到 5Hz。
        # 速度流要求"快而糙"，这里压到 20ms。
        try:
            ir.timeout = DurationMsg(sec=0, nanosec=self.ik_timeout_ns)
        except Exception:               # noqa: BLE001
            pass
        res = self._wait(self.ik.call_async(req), 1.0)
        if res is None or res.error_code.val != 1:
            return None
        names = list(res.solution.joint_state.name)
        pos = list(res.solution.joint_state.position)
        try:
            return [float(pos[names.index(j)]) for j in JOINTS]
        except ValueError:
            return None

    def _fk(self, q):
        if not self.fk.service_is_ready():
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = self.base_frame
        req.fk_link_names = [self.ee_link]
        req.robot_state.joint_state.name = list(JOINTS)
        req.robot_state.joint_state.position = [float(v) for v in q]
        res = self._wait(self.fk.call_async(req), 1.0)
        if res is None or res.error_code.val != 1 or not res.pose_stamped:
            return None
        p = res.pose_stamped[0].pose.position
        return (p.x, p.y, p.z)

    def _send(self, q, dt):
        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        pt.time_from_start = self._dur(dt * 1.6)
        traj.points = [pt]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self.act.send_goal_async(goal)      # 发了就走，不等结果

    def _target(self, t):
        """y–z 平面上的圆周。"""
        w = self.speed / max(self.radius, 1e-3)
        a = w * t
        return (self.center[0],
                self.center[1] + self.radius * math.sin(a),
                self.center[2] + self.radius * math.cos(a))

    def run(self):
        end = time.monotonic() + 90.0
        while rclpy.ok() and time.monotonic() < end:
            if (self.pos is not None and self.ik.service_is_ready()
                    and self.fk.service_is_ready()
                    and self.act.server_is_ready()):
                break
            time.sleep(0.2)
        else:
            self.get_logger().error("依赖没就绪（joint_states / compute_ik / JTC）")
            return

        self.get_logger().info(
            "自建速度流：圆心=%s 半径=%.3fm 速度=%.3fm/s 周期=%.0fms"
            % (self.center, self.radius, self.speed, 1000.0 / self.control_rate))

        dt_nominal = 1.0 / self.control_rate
        q_now = list(self.pos)
        qd_prev = [0.0] * 6          # 上一周期的关节速度（做加速度限幅用）
        t0 = time.monotonic()
        last_tick = t0
        last_log = 0.0
        sent = ik_fail = 0

        while rclpy.ok() and (time.monotonic() - t0) < self.duration:
            tick = time.monotonic()
            # 用实际周期，不用标称值：本环境循环约 200ms，用 40ms 会把加速度低估 5 倍
            dt = tick - last_tick
            last_tick = tick
            dt = max(0.005, min(0.5, dt))
            q_now = list(self.pos)          # 每周期锚定实测值
            t_rel = tick - t0
            # 控制用"预判点"（前馈），评估用"当前真实目标"（否则前馈效果会被抵消）
            p_target = self._target(t_rel + self.lead)
            p_ref = self._target(t_rel)

            q_target = self._ik(p_target, q_now)
            if q_target is None:
                ik_fail += 1
                time.sleep(dt)
                continue

            # 期望关节速度 = 位置差/dt，先按速度上限钳制，再按加速度上限钳制
            q_cmd = []
            for i in range(6):
                qd = (q_target[i] - q_now[i]) / dt
                qd = max(-self.vmax[i], min(self.vmax[i], qd))
                qdd = (qd - qd_prev[i]) / dt
                qdd = max(-self.amax[i], min(self.amax[i], qdd))
                qd = qd_prev[i] + qdd * dt
                qd_prev[i] = qd
                q_cmd.append(max(-self.jlimit, min(self.jlimit, q_now[i] + qd * dt)))

            self._send(q_cmd, dt)
            sent += 1

            # 跟踪误差（降频测量）
            if sent % max(1, self.fk_every) == 0:
                ee = self._fk(q_now)
                if ee is not None:
                    self.errors.append((t_rel, norm(sub(ee, p_ref))))

            now = time.monotonic()
            if now - last_log > 2.0:
                last_log = now
                e = self.errors[-1][1] * 1000 if self.errors else float("nan")
                rate = sent / max(now - t0, 1e-3)
                self.get_logger().info(
                    "  t=%.1fs  目标=(%.3f,%.3f,%.3f)  误差=%.1fmm  已发=%d  实际频率=%.1fHz  IK失败=%d"
                    % (now - t0, p_ref[0], p_ref[1], p_ref[2], e,
                       sent, rate, ik_fail))

            sleep = dt_nominal - (time.monotonic() - tick)
            if sleep > 0:
                time.sleep(sleep)

        if self.errors:
            import statistics
            total_t = max(time.monotonic() - t0, 1e-3)
            allv = [e for _, e in self.errors]
            ss = [e for t, e in self.errors if t >= 5.0]
            self.get_logger().info(
                "结束：%d 周期（平均 %.1f Hz），IK 失败 %d 次，"
                "全程均值 %.1fmm，稳态(t>5s) 均值 %.1fmm / 最大 %.1fmm"
                % (sent, sent / total_t, ik_fail,
                   1000 * statistics.mean(allv),
                   1000 * (statistics.mean(ss) if ss else float("nan")),
                   1000 * (max(ss) if ss else float("nan"))))
        else:
            self.get_logger().warn("结束：没有采到误差数据")


def main(args=None):
    rclpy.init(args=args)
    node = VelocityServo()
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
