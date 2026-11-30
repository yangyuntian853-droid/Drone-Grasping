#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""粗精分级接近控制器（专利 2 的决策层 + 专利 1 的执行层原型）。

流程
----
    IDLE            等视觉 + 服务就绪
    S1_COARSE_FAR   MoveIt 规划器  -> 走到"正对点"（机腹法向外 250mm）
    S2_COARSE_NEAR  笛卡尔直线     -> 推进到判据切换点（d_n ≈ d_switch）
    S3_FINE_SERVO   笛卡尔冲刺     -> 推进到"预判位姿 + standoff"
    DONE            吸盘端面距机腹 standoff_final

核心判据
--------
    R = d_n / (|v_n| * T_pred)
    d_n: 沿机腹法向的剩余距离；v_n: 目标沿法向的速度分量
    滞回：R < r_in 切入精级；R > r_out 退回粗级
    退化保护：v_n < v_min 时改用 d_n < d_switch

执行方式说明
------------
本机 Gazebo 的实时因子常常只有 0.1 左右，高频"流式伺服"在这个环境里
会被仿真时间拖垮（每条 40ms 的轨迹在墙钟上要跑 300ms，注定被下一条抢占）。
因此这里改成分段下发**形状规整的短轨迹**，每段都由笛卡尔直线 + 逐点 IK 生成，
段与段之间由判据决定是否切换——决策层逻辑与真正的伺服版本完全一致，
换成真机/实时仿真时只需把 _dense_trajectory 换成高频流式下发即可。
"""

import math
import threading
import time
from collections import deque

import rclpy
import rclpy.time
import tf2_ros
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration as DurationMsg

from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, MotionPlanRequest,
                             OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import GetPositionIK
from shape_msgs.msg import SolidPrimitive

from aubo_track_demo.geometry_utils import (add, clamp_norm, dot, norm,
                                            normalize, scale, sub,
                                            tool_orientation)

JOINTS = [
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
]


class ApproachController(Node):

    def __init__(self):
        super().__init__("approach_controller")
        self.cb_group = ReentrantCallbackGroup()
        gp = self.declare_parameter

        # ---------------- 几何 ----------------
        self.base_frame = gp("base_frame", "base_link").value
        self.ee_link = gp("ee_link", "wrist3_Link").value
        self.group_name = gp("group_name", "aubo_arm").value
        self.belly_point = tuple(float(v) for v in
                                 gp("belly_point", [0.70, 0.0, 0.30]).value)
        self.normal_out = normalize(tuple(float(v) for v in
                                          gp("surface_normal", [-1.0, 0.0, 0.0]).value))
        self.standoff_final = float(gp("standoff_final", 0.010).value)
        self.standoff_approach = float(gp("standoff_approach", 0.25).value)

        # ---------------- 判据 ----------------
        self.t_pred = float(gp("t_pred", 0.10).value)
        self.r_in = float(gp("r_in", 3.0).value)
        self.r_out = float(gp("r_out", 5.0).value)
        self.d_switch = float(gp("d_switch", 0.15).value)
        self.v_min = float(gp("v_min", 0.01).value)

        # ---------------- 控制 ----------------
        self.lpf_tau = float(gp("lpf_tau", 0.15).value)
        self.path_speed = float(gp("path_speed", 0.10).value)
        self.fine_speed = float(gp("fine_speed", 0.20).value)
        self.step = float(gp("step", 0.004).value)
        self.reach_tol = float(gp("reach_tol", 0.002).value)
        self.start_delay = float(gp("start_delay", 3.0).value)
        # 规划速度缩放：Gazebo 里关节跟不上太快的轨迹（实测 0.3 会少走 ~0.6 rad），
        # 巡检验证 0.2 rad/s 量级时跟踪是精确的，所以这里压到 0.05。
        self.plan_speed_scale = float(gp("plan_speed_scale", 0.05).value)
        # 速度估计保护：时间窗太短会把 1mm 噪声放大成 1m/s，
        # 进而让预判点飞到几米外（实测会把手臂顶穿机腹 14cm）。
        self.vel_min_span = float(gp("vel_min_span", 0.15).value)
        self.vel_max = float(gp("vel_max", 0.50).value)
        self.pred_max = float(gp("pred_max", 0.30).value)
        # 反应时间：用来把"再过 t_react 秒会不会撞上"算进终止判据，
        # 避免目标迎面飞来时手臂刹不住而穿过机腹平面。
        self.t_react = float(gp("t_react", 0.08).value)

        # 派生量
        self.dir_in = scale(self.normal_out, -1.0)
        self.q_tool = tool_orientation(self.dir_in)
        self.p_approach = add(self.belly_point,
                              scale(self.normal_out, self.standoff_approach))

        # ---------------- 状态 ----------------
        self.state = "IDLE"
        self.state_pub = self.create_publisher(String, "/approach/state", 10)

        self.meas_pos = None
        self.meas_time = 0.0
        self.p_lpf = None
        self.hist = deque()
        self.vel_prev = (0.0, 0.0, 0.0)
        self.joint_pos = None
        self.q_last = None
        self.goal_handle = None

        self.entry_done = False
        self.t_state = time.monotonic()
        self.stop_ctrl = False
        self._last_log = 0.0
        self._last_diag = 0.0
        self.fine_attempts = 0

        # ---------------- 接口 ----------------
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.ik_client = self.create_client(
            GetPositionIK, "/compute_ik", callback_group=self.cb_group)
        self.plan_client = ActionClient(
            self, MoveGroup, "/move_action", callback_group=self.cb_group)
        self.jtc_client = ActionClient(
            self, FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
            callback_group=self.cb_group)

        self.create_subscription(
            PoseStamped, "/vision/target_pose", self.on_vision, 10,
            callback_group=self.cb_group)
        self.create_subscription(
            JointState, "/joint_states", self.on_joints, 10,
            callback_group=self.cb_group)

        self.get_logger().info(
            "belly=%s  dir_in=%s  p_app=%s"
            % (self.belly_point, self.dir_in,
               tuple(round(v, 3) for v in self.p_approach)))
        self.get_logger().info(
            "criterion: R = d_n/(|v_n|*%.2f), r_in=%.1f, r_out=%.1f, d_switch=%.3f"
            % (self.t_pred, self.r_in, self.r_out, self.d_switch))

    # ================= 回调 =================
    def on_vision(self, msg):
        self.meas_pos = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)
        self.meas_time = time.monotonic()

    def on_joints(self, msg):
        if not set(JOINTS).issubset(set(msg.name)):
            return
        self.joint_pos = [float(msg.position[msg.name.index(j)]) for j in JOINTS]

    # ================= 小工具 =================
    @staticmethod
    def _dur(seconds):
        sec = int(seconds)
        nsec = int((seconds - sec) * 1e9)
        return DurationMsg(sec=sec, nanosec=nsec)

    def _wait_future(self, fut, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            time.sleep(0.002)
        if not fut.done():
            return None
        try:
            return fut.result()
        except Exception as exc:        # noqa: BLE001
            self.get_logger().warn("future error: %s" % exc)
            return None

    def _ee_position(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.base_frame, self.ee_link, rclpy.time.Time())
        except Exception:               # noqa: BLE001
            return None
        t = tf.transform.translation
        return (t.x, t.y, t.z)

    def _servers_ready(self):
        return (self.ik_client.service_is_ready()
                and self.jtc_client.server_is_ready()
                and self.plan_client.server_is_ready())

    def _diag(self, ee, extra=""):
        now = time.monotonic()
        if now - self._last_diag < 2.0:
            return
        self._last_diag = now
        self.get_logger().info(
            "DIAG ee=%s joints=%s vision=%s ik=%s jtc=%s plan=%s %s"
            % (ee is not None, self.joint_pos is not None, self.meas_pos is not None,
               self.ik_client.service_is_ready(),
               self.jtc_client.server_is_ready(),
               self.plan_client.server_is_ready(), extra))

    def _enter(self, new_state, reason=""):
        if new_state == self.state:
            return
        self.get_logger().info("[STATE] %s -> %s   (%s)" % (self.state, new_state, reason))
        self.state = new_state
        self.state_pub.publish(String(data=new_state))
        self.t_state = time.monotonic()
        self.entry_done = False

    # ================= IK =================
    def _ik(self, p, seed):
        if not self.ik_client.service_is_ready():
            return None
        req = GetPositionIK.Request()
        ir = req.ik_request
        ir.group_name = self.group_name
        ir.ik_link_name = self.ee_link
        ir.pose_stamped.header.frame_id = self.base_frame
        ir.pose_stamped.header.stamp = self.get_clock().now().to_msg()
        ir.pose_stamped.pose.position.x = float(p[0])
        ir.pose_stamped.pose.position.y = float(p[1])
        ir.pose_stamped.pose.position.z = float(p[2])
        ir.pose_stamped.pose.orientation.x = self.q_tool[0]
        ir.pose_stamped.pose.orientation.y = self.q_tool[1]
        ir.pose_stamped.pose.orientation.z = self.q_tool[2]
        ir.pose_stamped.pose.orientation.w = self.q_tool[3]
        ir.avoid_collisions = False
        ir.robot_state.joint_state.name = list(JOINTS)
        ir.robot_state.joint_state.position = [float(v) for v in seed]
        try:
            ir.timeout = DurationMsg(sec=0, nanosec=50000000)
        except Exception:               # noqa: BLE001
            pass

        res = self._wait_future(self.ik_client.call_async(req), 0.5)
        if res is None or res.error_code.val != 1:
            return None
        names = list(res.solution.joint_state.name)
        pos = list(res.solution.joint_state.position)
        try:
            return [float(pos[names.index(j)]) for j in JOINTS]
        except ValueError:
            return None

    # ================= 轨迹 =================
    def _dense_trajectory(self, p_start, p_end, speed, seed):
        """笛卡尔直线 -> 逐点 IK -> JointTrajectory。"""
        d = norm(sub(p_end, p_start))
        if d < 1e-4:
            return None
        n = max(2, int(math.ceil(d / self.step)) + 1)
        dt = (d / (n - 1)) / max(speed, 1e-3)

        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)
        q = list(seed)
        t = 0.0
        for i in range(1, n):
            s = i / float(n - 1)
            p = add(p_start, scale(sub(p_end, p_start), s))
            qq = self._ik(p, q)
            if qq is None:
                qq = self._ik(p, seed)
            if qq is None:
                self.get_logger().error("IK failed at %.0f%% of the path" % (s * 100.0))
                return None
            jump = max(abs(a - b) for a, b in zip(qq, q))
            if jump > 0.7:
                # 解跳到别的分支了，回到上一个解重试一次
                qq2 = self._ik(p, q)
                if qq2 is not None and max(abs(a - b) for a, b in zip(qq2, q)) < jump:
                    qq = qq2
            q = qq
            t += dt
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            pt.time_from_start = self._dur(t)
            traj.points.append(pt)
        return traj

    def _send_action(self, client, goal, timeout):
        if not client.wait_for_server(timeout_sec=5.0):
            return None
        gh = self._wait_future(client.send_goal_async(goal), timeout)
        if gh is None or not gh.accepted:
            return None
        return gh

    def _wait_done(self, gh, dur_sim):
        """等动作进入终态。

        关键：等待上限按「轨迹仿真时长 × 放大系数」给，不能用固定的墙钟秒数。
        仿真实时因子可能只有 0.05，3.6s 的轨迹在墙钟上要 70s+；
        用固定 40s 会把还在跑的上一条轨迹掐断，表现为「每段都少走一截」。
        """
        fut = gh.get_result_async()
        budget = max(60.0, dur_sim * 40.0 + 60.0)
        deadline = time.monotonic() + budget
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not fut.done():
            return None
        try:
            return fut.result()
        except Exception:               # noqa: BLE001
            return None

    def _remap(self, traj):
        names = list(traj.joint_names)
        if names == list(JOINTS):
            return traj
        if not set(JOINTS).issubset(set(names)):
            return None
        idx = [names.index(j) for j in JOINTS]
        out = JointTrajectory()
        out.joint_names = list(JOINTS)
        for p in traj.points:
            q = JointTrajectoryPoint()
            q.positions = [float(p.positions[i]) for i in idx]
            q.time_from_start = p.time_from_start
            out.points.append(q)
        return out

    def _start_traj(self, traj):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        self.goal_handle = self._send_action(self.jtc_client, goal, 5.0)
        return self.goal_handle is not None

    def _goal_done(self):
        return self.goal_handle is not None and self.goal_handle.status >= 4

    # ================= MoveIt 规划 =================
    def _build_plan_request(self, target_pos):
        req = MotionPlanRequest()
        req.group_name = self.group_name
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = self.plan_speed_scale
        req.max_acceleration_scaling_factor = self.plan_speed_scale

        ws = req.workspace_parameters
        ws.header.frame_id = self.base_frame
        ws.min_corner.x, ws.min_corner.y, ws.min_corner.z = -1.5, -1.5, -0.5
        ws.max_corner.x, ws.max_corner.y, ws.max_corner.z = 1.5, 1.5, 2.0

        c = Constraints()

        pc = PositionConstraint()
        pc.header.frame_id = self.base_frame
        pc.link_name = self.ee_link
        pc.weight = 1.0
        bv = BoundingVolume()
        sp = SolidPrimitive()
        sp.type = SolidPrimitive.BOX
        sp.dimensions = [0.004, 0.004, 0.004]
        bv.primitives = [sp]
        target = Pose()
        target.position.x = float(target_pos[0])
        target.position.y = float(target_pos[1])
        target.position.z = float(target_pos[2])
        target.orientation.x = self.q_tool[0]
        target.orientation.y = self.q_tool[1]
        target.orientation.z = self.q_tool[2]
        target.orientation.w = self.q_tool[3]
        bv.primitive_poses = [target]
        pc.constraint_region = bv
        c.position_constraints = [pc]

        oc = OrientationConstraint()
        oc.header.frame_id = self.base_frame
        oc.link_name = self.ee_link
        oc.orientation = target.orientation
        oc.absolute_x_axis_tolerance = 0.02
        oc.absolute_y_axis_tolerance = 0.02
        oc.absolute_z_axis_tolerance = 0.02
        oc.weight = 1.0
        c.orientation_constraints = [oc]

        req.goal_constraints = [c]
        req.start_state.is_diff = False
        req.start_state.joint_state.name = list(JOINTS)
        req.start_state.joint_state.position = [float(v) for v in self.joint_pos]
        return req

    def _plan_and_run(self, target_pos, timeout=40.0):
        goal = MoveGroup.Goal()
        goal.request = self._build_plan_request(target_pos)
        goal.planning_options.plan_only = True
        goal.planning_options.look_around = False
        goal.planning_options.replan = False
        self.get_logger().info("MoveIt planning to %s ..."
                               % (tuple(round(v, 3) for v in target_pos),))

        gh = self._send_action(self.plan_client, goal, 10.0)
        if gh is None:
            self.get_logger().error("planning request rejected")
            return False
        res = self._wait_future(gh.get_result_async(), 25.0)
        if res is None:
            self.get_logger().error("planning timed out")
            return False
        if res.result.error_code.val != 1:
            self.get_logger().error("planner failed, code %d" % res.result.error_code.val)
            return False
        traj = self._remap(res.result.planned_trajectory.joint_trajectory)
        if traj is None or len(traj.points) == 0:
            self.get_logger().error("planner returned an unusable trajectory")
            return False

        self.get_logger().info("plan OK: %d points" % len(traj.points))
        self.last_cmd = [float(v) for v in traj.points[-1].positions]
        dur = (traj.points[-1].time_from_start.sec
               + traj.points[-1].time_from_start.nanosec * 1e-9)
        jgoal = FollowJointTrajectory.Goal()
        jgoal.trajectory = traj
        jgh = self._send_action(self.jtc_client, jgoal, 5.0)
        if jgh is None:
            self.get_logger().error("JTC rejected the planned trajectory")
            return False
        self.goal_handle = jgh
        jres = self._wait_done(jgh, dur)
        if jres is None:
            self.get_logger().warn("trajectory did not finish in time (%.1fs sim)" % dur)
            return True
        code = jres.result.error_code
        if code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().warn("JTC finished with error_code=%d" % code)
        return True

    # ================= 主循环 =================
    def start_control_thread(self):
        self._thread = threading.Thread(target=self._control_loop, daemon=True)
        self._thread.start()

    def _control_loop(self):
        while rclpy.ok() and not self.stop_ctrl:
            now = time.monotonic()
            try:
                self._step()
            except Exception as exc:    # noqa: BLE001
                self.get_logger().error("control loop exception: %s" % exc)
                self._enter("FAIL", str(exc))
                time.sleep(0.5)
                continue
            sleep = 0.05 - (time.monotonic() - now)
            if sleep > 0:
                time.sleep(sleep)

    def _step(self):
        ee = self._ee_position()
        if ee is None or self.joint_pos is None or self.meas_pos is None \
                or time.monotonic() - self.meas_time > 3.0:
            self._diag(ee)
            return

        meas = self.meas_pos
        if self.p_lpf is None:
            self.p_lpf = meas
        else:
            a = 0.25
            self.p_lpf = add(self.p_lpf, scale(sub(meas, self.p_lpf), a))

        hist = self.hist
        hist.append((self.get_clock().now().nanoseconds * 1e-9, meas))
        while len(hist) > 2 and hist[-1][0] - hist[0][0] > 0.3:
            hist.popleft()
        vel = (0.0, 0.0, 0.0)
        if len(hist) >= 2:
            t0, p0 = hist[0]
            t1, p1 = hist[-1]
            span = t1 - t0
            # 时间窗必须够长，否则噪声会被放大成荒谬的速度
            if span >= self.vel_min_span:
                vel = scale(sub(p1, p0), 1.0 / span)
                vel = clamp_norm(vel, self.vel_max)
            else:
                vel = self.vel_prev
        self.vel_prev = vel

        d_n = dot(sub(meas, ee), self.dir_in)
        v_n = dot(vel, self.dir_in)
        v_abs = abs(v_n)
        r = (d_n / (v_abs * self.t_pred)) if v_abs > 1e-6 else float("inf")
        # 退化判定要看"速度大小"，不能带方向：
        # 目标朝机器人飞来时 v_n 是负的，那是 R 判据最该生效的时候。
        use_ratio = v_abs >= self.v_min
        switch = (use_ratio and r < self.r_in) or ((not use_ratio) and d_n <= self.d_switch)

        now = time.monotonic()
        if now - self._last_log > 2.0:
            self._last_log = now
            self.get_logger().info(
                "[%s] d_n=%.3fm  v_n=%.3fm/s  R=%.1f  mode=%s  goal=%s"
                % (self.state, d_n, v_n, r,
                   "ratio" if use_ratio else "distance",
                   self.goal_handle.status if self.goal_handle else "-"))

        # ---------------- 状态机 ----------------
        if self.state == "IDLE":
            if self._servers_ready() and now - self.t_state > self.start_delay:
                self.get_logger().info(
                    "start: ee=%s  d_n=%.3fm"
                    % (tuple(round(v, 3) for v in ee), d_n))
                self._enter("S1_COARSE_FAR", "vision + services ready")
            else:
                self._diag(ee, "state=IDLE")
            return

        if self.state == "S1_COARSE_FAR":
            if not self.entry_done:
                self.entry_done = True
                ok = self._plan_and_run(self.p_approach)
                ee2 = self._ee_position()
                cmd = getattr(self, "last_cmd", None)
                if cmd is not None and self.joint_pos:
                    diffs = [abs(a - b) for a, b in zip(cmd, self.joint_pos)]
                    k = diffs.index(max(diffs))
                    self.get_logger().info(
                        "tracking check: max|cmd-actual| = %.3f rad on %s "
                        "(cmd=%.3f act=%.3f) | cmd=%s act=%s"
                        % (diffs[k], JOINTS[k], cmd[k], self.joint_pos[k],
                           [round(v, 2) for v in cmd],
                           [round(v, 2) for v in self.joint_pos]))
                if ee2 is not None:
                    self.get_logger().info(
                        "S1 done (ok=%s), ee=%s, |ee-p_app|=%.1fmm"
                        % (ok, tuple(round(v, 3) for v in ee2),
                           norm(sub(ee2, self.p_approach)) * 1000.0))
                self._enter("S2_COARSE_NEAR", "coarse far segment finished")
            return

        if self.state == "S2_COARSE_NEAR":
            if not self.entry_done:
                self.entry_done = True
                # 粗级一直推进到最终 standoff，途中由判据决定是否交棒。
                # 若只推到 d_switch，R 判据（v_n 大时要在 d_n≈0.06 才成立）永远来不及触发。
                p_stop = add(self.p_lpf,
                             scale(self.normal_out, self.standoff_final))
                traj = self._dense_trajectory(ee, p_stop, self.path_speed, self.joint_pos)
                if traj is None:
                    self.get_logger().warn("cartesian build failed -> straight to FINE")
                    self._enter("S3_FINE_SERVO", "no coarse path")
                    return
                self.q_last = list(traj.points[-1].positions)
                self.get_logger().info(
                    "coarse near: %d points to d_n=%.3f" % (len(traj.points), self.d_switch))
                if not self._start_traj(traj):
                    self._enter("FAIL", "JTC refused the coarse path")
                return

            if switch:
                self.get_logger().info(
                    "[SWITCH] d_n=%.3f v_n=%.3f R=%.1f -> FINE" % (d_n, v_n, r))
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
                self._enter("S3_FINE_SERVO", "R criterion triggered")
                return
            if self._goal_done():
                self.get_logger().info("coarse path finished at d_n=%.3f" % d_n)
                self._enter("S3_FINE_SERVO", "coarse path finished")
            return

        if self.state == "S3_FINE_SERVO":
            if not self.entry_done:
                self.entry_done = True
                self.fine_attempts = 0
                # 预判到"接触时刻"：闭合速度 = 自身逼近速度 + 目标迎面速度
                closing = self.fine_speed + max(0.0, -v_n)
                t_go = (d_n - self.standoff_final) / max(closing, 1e-3)
                t_go = max(0.0, min(0.6, t_go))
                p_pred = add(meas, clamp_norm(scale(vel, t_go), self.pred_max))
                p_goal = add(p_pred, scale(self.normal_out, self.standoff_final))
                self.get_logger().info(
                    "fine: d_n=%.3f v_n=%+.3f closing=%.3f t_go=%.2fs"
                    % (d_n, v_n, closing, t_go))
                if d_n <= self.standoff_final + self.reach_tol:
                    self.get_logger().info(
                        "*** CONTACT *** standoff = %.1f mm" % (d_n * 1000.0))
                    self._enter("DONE", "already at standoff")
                    return
                seed = self.q_last if self.q_last is not None else self.joint_pos
                traj = self._dense_trajectory(ee, p_goal, self.fine_speed, seed)
                if traj is None:
                    self.get_logger().error("fine cartesian build failed")
                    self._enter("FAIL", "no fine path")
                    return
                self.get_logger().info(
                    "fine servo: %d points, %.1f mm to go"
                    % (len(traj.points), norm(sub(p_goal, ee)) * 1000.0))
                if not self._start_traj(traj):
                    self._enter("FAIL", "JTC refused the fine path")
                return

            # 预测式终止：把"再过 t_react 秒"也算进来，
            # 目标迎面飞来时提前收手，避免穿过机腹平面。
            d_pred = d_n + v_n * self.t_react
            if d_pred <= self.standoff_final + self.reach_tol:
                self.get_logger().info(
                    "*** CONTACT *** standoff = %.1f mm (pred %.1f mm, target %.1f mm)"
                    % (d_n * 1000.0, d_pred * 1000.0, self.standoff_final * 1000.0))
                self._enter("DONE", "reached standoff")
                return
            if self._goal_done():
                leftover = d_n - self.standoff_final
                if leftover > self.reach_tol and self.fine_attempts < 8:
                    # 仿真里控制器跟不满，就再补一段（闭环收敛）
                    self.fine_attempts += 1
                    p_goal = add(meas, scale(self.normal_out, self.standoff_final))
                    speed = min(self.fine_speed, max(0.03, leftover * 1.5))
                    traj = self._dense_trajectory(ee, p_goal, speed, self.joint_pos)
                    if traj is not None and self._start_traj(traj):
                        self.get_logger().info(
                            "fine top-up #%d: %.1f mm to go"
                            % (self.fine_attempts, leftover * 1000.0))
                        return
                self.get_logger().warn(
                    "fine segment finished at d_n=%.3f (target %.3f)" % (d_n, self.standoff_final))
                self._enter("DONE", "fine segment finished")
            return

        # DONE / FAIL：保持


def main(args=None):
    rclpy.init(args=args)
    node = ApproachController()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    node.start_control_thread()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_ctrl = True
        time.sleep(0.1)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
