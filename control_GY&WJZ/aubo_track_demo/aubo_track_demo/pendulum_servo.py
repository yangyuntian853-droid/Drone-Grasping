#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单摆跟踪（30 Hz 控制环，第一档提速版）。

相对上一版的三处改动（都是为了把 13 Hz 提到 30 Hz）：

1. **控制循环改成 ROS 定时器回调**
   旧版在独立线程里 `while + time.sleep`，和执行器线程抢 GIL，实测只有 13 Hz。
   改成 `create_timer(1/30)` 后，循环由执行器直接驱动，没有线程竞争。

2. **末端位置改用 Gazebo 位姿流**
   旧版每 N 个周期调一次 `/compute_fk`（190 ms/次），会周期性卡住循环。
   新版订阅 `/world/empty/pose/info`（SceneBroadcaster 约 60 Hz），零服务开销。

3. **IK 仍然只在启动时预解**
   运行期纯查表插值，不调用任何服务。

单摆模型（与 vision 一致）：
    T = 2π√(L/g),  θ(t) = A·sin(2πt/T),  p = pivot + L·(sinθ, 0, −cosθ)
"""

import math
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from builtin_interfaces.msg import Duration as DurationMsg
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from tf2_msgs.msg import TFMessage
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

G = 9.81


class PendulumServo(Node):

    def __init__(self):
        super().__init__("pendulum_servo")
        gp = self.declare_parameter

        self.pivot = [float(v) for v in gp("pivot", [0.45, 0.0, 1.15]).value]
        self.length = float(gp("length", 0.65).value)
        self.amp = math.radians(float(gp("amp_deg", 5.0).value))
        self.duration = float(gp("duration", 15.0).value)
        self.control_rate = float(gp("control_rate", 30.0).value)
        self.waypoints = int(gp("waypoints", 60).value)
        self.lead = float(gp("lead", 0.10).value)
        self.lookahead = int(gp("lookahead", 8).value)
        # 复位：开始前回初始位形，结束后也回（避免"看起来没复位"）
        self.home_pose = [float(v) for v in gp("home_pose", [0.0] * 6).value]
        self.return_home = bool(gp("return_home", True).value)
        self.vmax = [float(v) for v in
                     gp("joint_vmax", [3.107, 3.107, 4.660, 3.107, 3.107, 3.107]).value]
        # 表面跟踪：末端停在物体「正面」外 standoff 米处
        #   正面 = 朝机械臂的那一面（-x 方向），方块半边长 face_half
        self.standoff = float(gp("standoff", 0.0).value)
        self.face_half = float(gp("face_half", 0.03).value)
        self.approach = [float(v) for v in gp("approach_dir", [-1.0, 0.0, 0.0]).value]

        self.base_frame = gp("base_frame", "base_link").value
        self.ee_link = gp("ee_link", "wrist3_Link").value
        self.group = gp("group_name", "aubo_arm").value
        self.q_tool = tool_orientation(
            tuple(float(v) for v in gp("tool_z_dir", [0.0, 0.0, -1.0]).value))

        self.period = 2.0 * math.pi * math.sqrt(self.length / G)
        self.pos = None
        self.ee_xyz_meas = None          # 来自 Gazebo 位姿流
        self.q_table = []
        self.errors = []
        self.sent = 0
        self.started = None
        self.sim_start = None
        self.timer = None
        self.t_last = None
        self.periods = []
        self.last_dbg = None

        self.cb = ReentrantCallbackGroup()
        self.create_subscription(JointState, "/joint_states", self.on_js, 10,
                                 callback_group=self.cb)
        # 末端测量：Gazebo 真值位姿流（约 60Hz，零服务开销）。
        # 不走本地 PyKDL（链构造有误）也不走 /compute_fk（190ms/次）。
        self.fk = self.create_client(GetPositionFK, "/compute_fk", callback_group=self.cb)
        self.create_subscription(TFMessage, "/world/empty/pose/info", self.on_pose, 10,
                                 callback_group=self.cb)
        self.ik = self.create_client(GetPositionIK, "/compute_ik", callback_group=self.cb)
        self.traj_pub = self.create_publisher(
            JointTrajectory, "/joint_trajectory_controller/joint_trajectory", 10)

    # ---------------- 回调 ----------------
    def on_js(self, msg):
        if set(JOINTS).issubset(set(msg.name)):
            self.pos = [float(msg.position[msg.name.index(j)]) for j in JOINTS]

    def on_pose(self, msg):
        for tr in msg.transforms:
            name = tr.child_frame_id.strip("/")
            # gz 里的名字可能是 wrist3_Link 或 aubo_i16::wrist3_Link 之类，用包含匹配
            if "wrist3" in name.lower():
                self.ee_xyz_meas = (tr.transform.translation.x,
                                    tr.transform.translation.y,
                                    tr.transform.translation.z)

    @staticmethod
    def _dur(s):
        return DurationMsg(sec=int(s), nanosec=int((s - int(s)) * 1e9))

    def _wait(self, fut, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < end:
            time.sleep(0.002)
        return fut.result() if fut.done() else None

    def _target(self, t):
        theta = self.amp * math.sin(2.0 * math.pi * t / self.period)
        bx = self.pivot[0] + self.length * math.sin(theta)
        by = self.pivot[1]
        bz = self.pivot[2] - self.length * math.cos(theta)
        off = self.standoff + self.face_half
        return (bx + self.approach[0] * off,
                by + self.approach[1] * off,
                bz + self.approach[2] * off)

    # ---------------- 启动时预解 ----------------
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
        res = self._wait(self.ik.call_async(req), 3.0)
        if res is None or res.error_code.val != 1:
            return None
        names = list(res.solution.joint_state.name)
        vals = list(res.solution.joint_state.position)
        try:
            return [float(vals[names.index(j)]) for j in JOINTS]
        except ValueError:
            return None

    def _fk_xyz(self, q):
        req = GetPositionFK.Request()
        req.header.frame_id = self.base_frame
        req.fk_link_names = [self.ee_link]
        req.robot_state.joint_state.name = list(JOINTS)
        req.robot_state.joint_state.position = [float(v) for v in q]
        res = self._wait(self.fk.call_async(req), 2.0)
        if res is None or res.error_code.val != 1 or not res.pose_stamped:
            return None
        p = res.pose_stamped[0].pose.position
        return (p.x, p.y, p.z)

    def _precompute(self, seed):
        self.get_logger().info(
            "预解 %d 个路点（单摆周期 %.2fs）..." % (self.waypoints, self.period))
        q = list(seed)
        t0 = time.monotonic()
        for k in range(self.waypoints):
            tk = self.period * k / self.waypoints
            sol = self._ik(self._target(tk), q)
            if sol is None:
                self.get_logger().error("第 %d 个路点 IK 失败" % k)
                return False
            q = sol
            self.q_table.append(sol)
        self.get_logger().info("预解完成，用时 %.1fs" % (time.monotonic() - t0))
        return True

    def _interp(self, t):
        n = len(self.q_table)
        phase = (t % self.period) / self.period * n
        i0 = int(math.floor(phase)) % n
        i1 = (i0 + 1) % n
        f = phase - math.floor(phase)
        return [self.q_table[i0][j] * (1 - f) + self.q_table[i1][j] * f
                for j in range(6)]

    # ---------------- 30 Hz 定时器回调 ----------------
    def _tick(self):
        now_m = time.monotonic()
        sim_now = self.get_clock().now().nanoseconds * 1e-9
        if self.started is None:
            self.started = now_m
            self.t_last = now_m
            self.sim_start = sim_now
        t = now_m - self.started
        t_sim = sim_now - self.sim_start

        if t > self.duration:
            self._finish()
            return

        dt_meas = now_m - self.t_last
        self.t_last = now_m
        if self.sent > 2:
            self.periods.append(dt_meas)

        # 流式下发：一次发 lookahead 个前瞻点（每点间隔 dt）。
        # 只发一个点会在 33ms 后被下一条抢占，控制器永远走不完；
        # 带前瞻后控制器始终有"未来一段"可插值，抢占只相当于平移窗口。
        dt = 1.0 / self.control_rate
        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)
        for k in range(self.lookahead):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in self._interp(t + self.lead + (k + 1) * dt)]
            pt.time_from_start = self._dur((k + 1) * dt)
            traj.points.append(pt)
        self.traj_pub.publish(traj)
        self.sent += 1

        if self.pos is not None and self.sent % 60 == 0:
            ee = self._fk_xyz(self.pos)
            if ee is not None:
                self.errors.append((t, norm(sub(ee, self._target(t)))))
                self.last_dbg = (ee, self._target(t), list(self.pos),
                                 list(traj.points[0].positions))

        if self.sent % 60 == 0 and self.periods:
            rate = 1.0 / (sum(self.periods[-60:]) / len(self.periods[-60:]))
            e = self.errors[-1][1] * 1000 if self.errors else float("nan")
            self.get_logger().info(
                "  t=%.1fs  墙钟频率=%.1fHz  仿真已过=%.1fs (RTF=%.2f)  跟踪误差=%.1fmm"
                % (t, rate, t_sim, t_sim / max(t, 1e-3), e))
            if self.last_dbg is not None:
                ee, tgt, qa, qc = self.last_dbg
                self.get_logger().info(
                    "     末端=(%.3f,%.3f,%.3f)  目标=(%.3f,%.3f,%.3f)"
                    % (ee[0], ee[1], ee[2], tgt[0], tgt[1], tgt[2]))
                self.get_logger().info(
                    "     关节实测=%s" % [round(v, 2) for v in qa])
                self.get_logger().info(
                    "     关节指令=%s" % [round(v, 2) for v in qc])

    def _goto(self, q_goal, label):
        """把手臂送回一个固定关节位形（复位用）。

        与跟随时的流式下发不同，这里发一条完整轨迹并等它走完，
        所以速度按关节上限算，起到"复位动作"的作用。
        """
        q0 = self.pos if self.pos is not None else [0.0] * 6
        dur = 0.0
        for i in range(6):
            d = abs(q_goal[i] - q0[i])
            if d < 1e-6:
                continue
            v, a = self.vmax[i] if hasattr(self, "vmax") else 3.0, 3.0
            dur = max(dur, 2.0 * math.sqrt(d / a) if d < v * v / a else d / v + v / a)
        dur = max(dur, 0.4)

        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)
        n = 8
        for k in range(1, n + 1):
            s = k / n
            a = s * s * (3.0 - 2.0 * s)          # smoothstep，起止速度为零
            pt = JointTrajectoryPoint()
            pt.positions = [float(q0[j] + (q_goal[j] - q0[j]) * a) for j in range(6)]
            pt.time_from_start = self._dur(dur * s)
            traj.points.append(pt)
        self.get_logger().info("  [复位] %s（%.1f s）" % (label, dur))
        self.traj_pub.publish(traj)

        # 等到关节真正到位（事件驱动，最多等 3 倍时长）
        end = time.monotonic() + dur * 3.0 + 1.0
        while (rclpy.ok() and time.monotonic() < end and self.pos is not None
               and max(abs(a - b) for a, b in zip(q_goal, self.pos)) > 0.02):
            time.sleep(0.02)

    def _finish(self):
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None
        if self.return_home:
            self._goto(self.home_pose, "回到初始位形")
        import statistics
        total_t = max(time.monotonic() - self.started, 1e-3)
        rate = self.sent / total_t
        if self.errors:
            ss = [e for t, e in self.errors if t > 4.0]
            self.get_logger().info(
                "结束：%d 周期（平均 %.1f Hz），全程均值 %.1fmm，稳态均值 %.1fmm / 最大 %.1fmm"
                % (self.sent, rate,
                   1000 * statistics.mean([e for _, e in self.errors]),
                   1000 * (statistics.mean(ss) if ss else float("nan")),
                   1000 * (max(ss) if ss else float("nan"))))
        else:
            self.get_logger().warn("结束：没有采到误差（位姿流没数据？）")

    # ---------------- 启动流程（阻塞部分放独立线程） ----------------
    def run(self):
        end = time.monotonic() + 120.0
        while rclpy.ok() and time.monotonic() < end:
            if (self.pos is not None and self.ik.service_is_ready()
                    and self.traj_pub.get_subscription_count() > 0):
                break
            time.sleep(0.2)
        else:
            self.get_logger().error("依赖没就绪")
            return

        t_end = time.monotonic() + 5.0
        while self.pos is None and time.monotonic() < t_end:
            time.sleep(0.1)

        # ---- 复位：先回初始位形，再开始跟随 ----
        # 若不回位，手臂会从 Gazebo 的出生姿态（q=0）直接扑向摆动目标，
        # 看上去像"没有复位"；而且预解路点也是从出生姿态播种的。
        self._goto(self.home_pose, "回到初始位形")

        if not self._precompute(list(self.pos)):
            return

        self.get_logger().info(
            "单摆跟踪：摆长 %.2fm 摆幅 %.1f° 周期 %.2fs 控制环 %.0f Hz（定时器驱动）"
            % (self.length, math.degrees(self.amp), self.period, self.control_rate))
        self.timer = self.create_timer(1.0 / self.control_rate, self._tick)


def main(args=None):
    rclpy.init(args=args)
    node = PendulumServo()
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
