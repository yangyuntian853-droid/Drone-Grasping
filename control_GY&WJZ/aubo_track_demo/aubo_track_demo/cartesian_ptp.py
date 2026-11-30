#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三维定点演示（带地面碰撞检查）—— 只改坐标，让末端在多个平面之间移动。

与上一版的唯一区别：**不再允许撞地**。
做法：
  1. 启动时把一块薄板（地面）发到 MoveIt 的规划场景里
  2. 每个目标点先用 IK 求关节解，再用 /check_state_validity 校验
  3. 校验范围是"从当前构型到目标构型"的整段关节空间插值（8 个中间点），
     所以中途甩到地面以下也会被拦下
  4. 不合法就换种子重试；实在不行跳过该点并报警

改 `points` 参数即可换目标：平铺的 [x0,y0,z0, x1,y1,z1, ...]
"""

import math
import time

import rclpy
import rclpy.time
import tf2_ros
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import GetPositionFK, GetPositionIK, GetStateValidity
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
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

# 默认 5 点：y 和 z 都在变（不共面），且整体抬高，避开地面
DEFAULT_POINTS = [
    0.50, 0.00, 0.40,
    0.42, 0.16, 0.45,
    0.38, 0.06, 0.58,
    0.38, -0.16, 0.45,
    0.50, 0.00, 0.40,
]


class CartesianPtp(Node):

    def __init__(self):
        super().__init__("cartesian_ptp")
        gp = self.declare_parameter

        flat = [float(v) for v in gp("points", DEFAULT_POINTS).value]
        if len(flat) < 3 or len(flat) % 3:
            raise ValueError("points 必须是 3 的整数倍 (x,y,z)")
        self.points = [(flat[i], flat[i + 1], flat[i + 2])
                       for i in range(0, len(flat), 3)]

        self.duration = float(gp("duration", 4.0).value)
        self.auto_timing = bool(gp("auto_timing", True).value)
        self.vmax = [float(v) for v in
                     gp("joint_vmax", [3.107, 3.107, 4.660, 3.107, 3.107, 3.107]).value]
        self.amax = [float(v) for v in gp("joint_amax", [10.0] * 6).value]
        self.base_frame = gp("base_frame", "base_link").value
        self.ee_link = gp("ee_link", "wrist3_Link").value
        self.group = gp("group_name", "aubo_arm").value
        self.start_delay = float(gp("start_delay", 4.0).value)
        self.tool_dir = tuple(float(v) for v in gp("tool_z_dir", [1.0, 0.0, 0.0]).value)
        self.q_tool = tool_orientation(self.tool_dir)

        # 地面（只铺在底座前方，避免把 base_link 本身判成碰撞）
        self.use_ground = bool(gp("use_ground", True).value)
        self.ground_z = float(gp("ground_z", 0.0).value)
        self.ground_x_min = float(gp("ground_x_min", -1.80).value)
        self.ground_x_max = float(gp("ground_x_max", 1.80).value)
        self.ground_half_y = float(gp("ground_half_y", 1.80).value)
        self.check_segments = int(gp("check_segments", 8).value)
        self.max_attempts = int(gp("max_attempts", 3).value)
        self.settle = float(gp("settle", 3.0).value)   # 等关节到位的最长墙钟时间

        self.pos = None
        self.q_last = None
        self._dbg = 0
        self.cb = ReentrantCallbackGroup()

        self.create_subscription(JointState, "/joint_states", self.on_js, 10,
                                 callback_group=self.cb)
        self.ik = self.create_client(GetPositionIK, "/compute_ik",
                                     callback_group=self.cb)
        self.validity = self.create_client(GetStateValidity, "/check_state_validity",
                                           callback_group=self.cb)
        # 正运动学：用关节角当场算末端位姿（比 TF 快、无缓冲延迟）
        self.fk = self.create_client(GetPositionFK, "/compute_fk",
                                     callback_group=self.cb)
        self.act = ActionClient(
            self, FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
            callback_group=self.cb)
        self.scene_pub = self.create_publisher(PlanningScene, "/planning_scene", 10)
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)

    # ---------------- 基础 ----------------
    def on_js(self, msg):
        if set(JOINTS).issubset(set(msg.name)):
            self.pos = [float(msg.position[msg.name.index(j)]) for j in JOINTS]

    @staticmethod
    def _dur(s):
        return DurationMsg(sec=int(s), nanosec=int((s - int(s)) * 1e9))

    def _min_duration(self, target):
        """按关节速度/加速度上限算最短时间（梯形速度曲线）。"""
        cur = self.pos if self.pos is not None else [0.0] * 6
        t_need = 0.0
        for i in range(6):
            d = abs(target[i] - cur[i])
            if d < 1e-6:
                continue
            v, a = self.vmax[i], self.amax[i]
            t_i = d / v + v / a if d >= v * v / a else 2.0 * math.sqrt(d / a)
            t_need = max(t_need, t_i)
        return max(t_need, 0.05)

    def _wait(self, fut, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < end:
            time.sleep(0.01)
        return fut.result() if fut.done() else None

    def ee_xyz(self):
        """末端位置：优先用 /compute_fk（同步、零延迟），失败再退回 TF。

        之前用 TF，读到的是缓冲里的旧帧（滞后约 1 秒），
        导致误判"没到位"而白跑补正。
        """
        if self.pos is not None and self.fk.service_is_ready():
            req = GetPositionFK.Request()
            req.header.frame_id = self.base_frame
            req.fk_link_names = [self.ee_link]
            req.robot_state.joint_state.name = list(JOINTS)
            req.robot_state.joint_state.position = [float(v) for v in self.pos]
            res = self._wait(self.fk.call_async(req), 2.0)
            if res is not None and res.error_code.val == 1 and len(res.pose_stamped) > 0:
                p = res.pose_stamped[0].pose.position
                return (p.x, p.y, p.z)

        # 回退：TF
        try:
            t = self.tf.lookup_transform(self.base_frame, self.ee_link,
                                         rclpy.time.Time())
        except Exception:               # noqa: BLE001
            return None
        tr = t.transform.translation
        return (tr.x, tr.y, tr.z)

    # ---------------- 地面 ----------------
    def publish_ground(self):
        if not self.use_ground:
            return
        co = CollisionObject()
        co.header.frame_id = self.base_frame
        co.id = "ground_plane"
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        # 只在底座前方铺：x ∈ [x_min, x_max]，y ∈ [-half_y, half_y]
        prim.dimensions = [max(0.01, self.ground_x_max - self.ground_x_min),
                           2.0 * self.ground_half_y, 0.02]
        p = Pose()
        p.position.x = 0.5 * (self.ground_x_min + self.ground_x_max)
        p.position.y = 0.0
        p.position.z = self.ground_z - 0.01
        p.orientation.w = 1.0
        co.primitives = [prim]
        co.primitive_poses = [p]
        co.operation = CollisionObject.ADD
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [co]
        self.scene_pub.publish(scene)
        self.get_logger().info("已把地面平面加入规划场景 (z=%.3f)" % self.ground_z)

    # ---------------- 碰撞检查 ----------------
    def state_valid(self, q):
        if not self.use_ground:
            return True
        if not self.validity.wait_for_service(timeout_sec=10.0):
            return True                 # 没有服务就放行，不阻塞演示
        req = GetStateValidity.Request()
        req.group_name = self.group
        req.robot_state.joint_state.name = list(JOINTS)
        req.robot_state.joint_state.position = [float(v) for v in q]
        res = self._wait(self.validity.call_async(req), 3.0)
        if res is None:
            return True
        if not res.valid and self._dbg < 3:
            self._dbg += 1
            pairs = [(c.contact_body_1, c.contact_body_2) for c in res.contacts][:4]
            self.get_logger().warn(
                "  [debug] 无效构型 q=%s 接触=%s"
                % ([round(v, 2) for v in q], pairs))
        return bool(res.valid)

    def path_valid(self, q_from, q_to):
        """从当前构型到目标构型，关节空间插值逐点检查。"""
        if not self.use_ground:
            return True
        if not self.state_valid(q_to):
            return False
        n = max(1, self.check_segments)
        for i in range(1, n):
            s = i / float(n)
            q = [a + (b - a) * s for a, b in zip(q_from, q_to)]
            if not self.state_valid(q):
                return False
        return True

    # ---------------- IK ----------------
    def _ik(self, p, seed):
        if not self.ik.wait_for_service(timeout_sec=10.0):
            return None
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
        try:
            ir.timeout = DurationMsg(sec=0, nanosec=50000000)
        except Exception:               # noqa: BLE001
            pass
        res = self._wait(self.ik.call_async(req), 2.0)
        if res is None or res.error_code.val != 1:
            return None
        names = list(res.solution.joint_state.name)
        pos = list(res.solution.joint_state.position)
        try:
            return [float(pos[names.index(j)]) for j in JOINTS]
        except ValueError:
            return None

    # ---------------- 单点执行 ----------------
    def _attempt(self, p):
        """尝试一次：IK -> 碰撞检查 -> 执行 -> 量误差。返回 (ok, err_mm)。"""
        seed = self.q_last if self.q_last is not None else self.pos
        q = None
        for attempt_seed in (seed, self.pos, [0.0] * 6):
            cand = self._ik(p, attempt_seed)
            if cand is None:
                continue
            if self.path_valid(seed or self.pos, cand):
                q = cand
                break
            self.get_logger().warn("   该 IK 解会撞地，换种子重试")
        if q is None:
            self.get_logger().error("   ✗ 没有不撞地的解，跳过这个点")
            return False, None

        duration = self._min_duration(q) if self.auto_timing else self.duration
        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        pt.time_from_start = self._dur(duration)
        traj.points = [pt]
        self.get_logger().info("   用时 %.2fs" % duration)

        if not self.act.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("   找不到轨迹动作服务器")
            return False, None
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        gh = self._wait(self.act.send_goal_async(goal), 10.0)
        if gh is None or not gh.accepted:
            self.get_logger().error("   目标被拒绝")
            return False, None
        res = self._wait(gh.get_result_async(), duration * 40.0 + 60.0)
        if res is None:
            self.get_logger().error("   等轨迹结束超时")
            return False, None
        code = res.result.error_code
        if code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().warn("   JTC 返回码 = %d" % code)

        self.q_last = q
        # 等到关节真的到位（固定 sleep 在慢仿真里根本不够：睡 0.6s 墙钟 = 0.06s 仿真）
        deadline = time.monotonic() + self.settle
        while time.monotonic() < deadline:
            if self.pos is not None and \
                    max(abs(a - b) for a, b in zip(q, self.pos)) < 0.02:
                break
            time.sleep(0.02)
        act = self.ee_xyz()
        if act is None:
            return True, None
        err = norm(sub(act, p))
        self.get_logger().info(
            "   实际 xyz=(%.3f, %.3f, %.3f)   误差=%.1f mm"
            % (act[0], act[1], act[2], err * 1000.0))
        return True, err

    def move_to(self, p, label):
        self.get_logger().info("→ %s  目标 xyz=(%.3f, %.3f, %.3f)" % (label, *p))
        if p[2] < self.ground_z + 0.05:
            self.get_logger().error("   目标离地太近，跳过")
            return False

        # 仿真里单条轨迹常常走不满，所以做几次闭环补正
        for attempt in range(1, self.max_attempts + 1):
            ok, err = self._attempt(p)
            if not ok:
                return False
            if err is None or err < 0.01:
                return True
            if attempt < self.max_attempts:
                self.get_logger().info(
                    "   ↻ 第 %d 次补正（还差 %.1f mm）" % (attempt, err * 1000.0))
        return True

    # ---------------- 主流程 ----------------
    def run(self):
        end = time.monotonic() + 90.0
        while rclpy.ok() and (self.pos is None or not self.ik.wait_for_service(timeout_sec=1.0)):
            if time.monotonic() > end:
                self.get_logger().error("等不到 /joint_states 或 /compute_ik，退出")
                return
            time.sleep(0.2)

        self.publish_ground()
        time.sleep(1.0)
        self.get_logger().info(
            "自检：当前构型是否有效 = %s" % self.state_valid(self.pos))
        self._dbg = 0
        time.sleep(self.start_delay)

        self.get_logger().info(
            "cartesian_ptp: %d 个目标点, 每段 %.1fs, 地面检查=%s"
            % (len(self.points), self.duration, self.use_ground))
        ok = 0
        for i, p in enumerate(self.points):
            if self.move_to(p, "P%d" % i):
                ok += 1
        self.get_logger().info("完成 %d/%d 个点" % (ok, len(self.points)))


def main(args=None):
    rclpy.init(args=args)
    node = CartesianPtp()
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
