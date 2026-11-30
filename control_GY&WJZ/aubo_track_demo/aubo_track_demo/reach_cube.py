#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""立方体贴合（视觉闭环最小验证）：只靠视觉给的位置，把末端停到物体表面外。

===============================================================================
它验证什么
===============================================================================
"看到 → 规划 → 到位"这条链，且**控制节点不读 Gazebo 真值**：

    target_cube（Gazebo 里一个静态方块，80 mm）
        │ cube_vision 读一次位置，加 2 mm 噪声、加 100 ms 延迟，30 Hz 发出
        ▼
    /vision/target
        │ 本节点订阅
        ▼
    逆解 → 关节轨迹 → 控制器 → 末端

  验收标准：本文件里没有任何"方块在 (0.60, 0, 0.50)"这类常数，
  位置只来自 msg.pose.pose.position。

===============================================================================
两处关键机制
===============================================================================
1. 延迟补偿
   消息头里的 stamp 是**采集时刻**，不是收到时刻。若不补偿，末端永远追
   100 ms 之前的位置（目标速度 0.2 m/s 时就是 20 mm 的系统误差）。
   做法：(现在 − 采集时刻) × 目标速度，加到位置上。

2. 闭环补正
   JTC 常出现"报成功但没走到位"（尤其手臂完全伸展的位姿），实测可达
   50 mm。所以到位后用正解量一次实际位置，把残差补回目标点再走一遍，
   最多 3 次；本实施例 10.1 → 8.4 → 3.5 mm 收敛。

===============================================================================
import 说明
===============================================================================
  math / threading / time    标准库：距离、独立线程、墙钟计时
  rclpy                      ROS 2 Python 客户端
  rclpy.action.ActionClient  动作客户端（本节点用 action 发单条轨迹，省事）
  ReentrantCallbackGroup     可重入回调组，回调里同步等服务时不被自己阻塞
  MultiThreadedExecutor      多线程执行器，服务/订阅/定时器互不阻塞
  DurationMsg                builtin_interfaces 的时间戳类型（sec+nanosec）
  FollowJointTrajectory      控制器的关节轨迹动作类型
  PoseWithCovarianceStamped  视觉观测（位姿 + 6×6 协方差 + 时间戳）
  GetPositionIK/FK           MoveIt 的逆解/正解服务
  JointState                 /joint_states 实测关节角
  JointTrajectory/Point      下发的关节轨迹消息
  tool_orientation           本包工具函数：由"工具 z 轴朝向"生成四元数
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
from geometry_msgs.msg import PoseWithCovarianceStamped
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from aubo_track_demo.geometry_utils import tool_orientation

JOINTS = [
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
]


class ReachCube(Node):

    def __init__(self):
        super().__init__("reach_cube")
        gp = self.declare_parameter

        self.face_half = float(gp("face_half", 0.04).value)   # 80mm 立方体半边长
        self.standoff = float(gp("standoff", 0.02).value)     # 距面 2cm
        self.base_frame = gp("base_frame", "base_link").value
        self.ee_link = gp("ee_link", "wrist3_Link").value
        self.group = gp("group_name", "aubo_arm").value
        mode = str(gp("tool_mode", "x").value)
        vec = (1.0, 0.0, 0.0) if mode == "x" else (0.0, 0.0, -1.0)
        self.q_tool = tool_orientation(vec)
        self.vmax = [float(v) for v in
                     gp("joint_vmax", [3.107, 3.107, 4.660, 3.107, 3.107, 3.107]).value]
        self.amax = [float(v) for v in gp("joint_amax", [10.0] * 6).value]

        self.pos = None
        self.est = None            # (t_capture, x, y, z)
        self.vel = (0.0, 0.0, 0.0)
        self.vel_alpha = float(gp("vel_alpha", 0.90).value)
        self.vel_count = 0
        self.max_attempts = int(gp("max_attempts", 3).value)

        self.cb = ReentrantCallbackGroup()
        self.create_subscription(JointState, "/joint_states", self.on_js, 10,
                                 callback_group=self.cb)
        self.create_subscription(PoseWithCovarianceStamped, "/vision/target",
                                 self.on_vision, 10, callback_group=self.cb)
        self.ik = self.create_client(GetPositionIK, "/compute_ik", callback_group=self.cb)
        self.fk = self.create_client(GetPositionFK, "/compute_fk", callback_group=self.cb)
        self.act = ActionClient(
            self, FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
            callback_group=self.cb)

    # ---------- 订阅 ----------
    def on_js(self, msg):
        if set(JOINTS).issubset(set(msg.name)):
            self.pos = [float(msg.position[msg.name.index(j)]) for j in JOINTS]

    def on_vision(self, msg):
        cap = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        if self.est is not None:
            dt = max(cap - self.est[0], 1e-3)
            raw = ((p.x - self.est[1]) / dt,
                   (p.y - self.est[2]) / dt,
                   (p.z - self.est[3]) / dt)
            # 差分速度被噪声主导（2mm/33ms ≈ 0.06 m/s），必须低通
            a = self.vel_alpha
            self.vel = tuple(a * self.vel[i] + (1.0 - a) * raw[i] for i in range(3))
            self.vel_count += 1
        self.est = (cap, p.x, p.y, p.z)

    # ---------- 工具 ----------
    def _wait(self, fut, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < end:
            time.sleep(0.005)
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
        res = self._wait(self.ik.call_async(req), 5.0)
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
        res = self._wait(self.fk.call_async(req), 3.0)
        if res is None or res.error_code.val != 1 or not res.pose_stamped:
            return None
        p = res.pose_stamped[0].pose.position
        return (p.x, p.y, p.z)

    def _min_duration(self, target_q):
        cur = self.pos if self.pos is not None else [0.0] * 6
        t_need = 0.0
        for i in range(6):
            d = abs(target_q[i] - cur[i])
            if d < 1e-6:
                continue
            v, a = self.vmax[i], self.amax[i]
            t_need = max(t_need, d / v + v / a if d >= v * v / a else 2 * math.sqrt(d / a))
        return max(t_need, 0.3)

    def _move(self, q_goal):
        dur = self._min_duration(q_goal)
        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q_goal]
        pt.time_from_start = DurationMsg(sec=int(dur), nanosec=int((dur % 1) * 1e9))
        traj.points = [pt]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        gh = self._wait(self.act.send_goal_async(goal), 10.0)
        if gh is None or not gh.accepted:
            return False
        res = self._wait(gh.get_result_async(), dur * 40 + 30)
        if res is None:
            return False
        # 等关节到位（事件驱动）
        end = time.monotonic() + 6.0
        while time.monotonic() < end:
            if self.pos is not None and \
                    max(abs(a - b) for a, b in zip(q_goal, self.pos)) < 0.02:
                break
            time.sleep(0.02)
        return True

    # ---------- 主流程 ----------
    def run(self):
        self.get_logger().info("等待视觉估计 /vision/target ...")
        end = time.monotonic() + 120.0
        while rclpy.ok() and time.monotonic() < end:
            if (self.pos is not None and self.est is not None
                    and self.ik.service_is_ready() and self.act.server_is_ready()):
                break
            time.sleep(0.2)
        else:
            self.get_logger().error("依赖没就绪（视觉/关节/IK）")
            return

        # 多收几帧，估计稳定后再动
        time.sleep(0.6)
        cap, ex, ey, ez = self.est
        now = self.get_clock().now().nanoseconds * 1e-9
        lag = max(now - cap, 0.0)
        # 延迟补偿：用视觉给的速度（这里目标静止，v≈0）外推到当前时刻
        # 低速滤波收敛前不要用速度做补偿
        vx, vy, vz = self.vel if self.vel_count > 10 else (0.0, 0.0, 0.0)
        px = ex + vx * lag
        py = ey + vy * lag
        pz = ez + vz * lag
        self.get_logger().info(
            "视觉估计: p=(%.4f, %.4f, %.4f)  速度=(%.4f, %.4f, %.4f)  延迟=%.0f ms"
            % (px, py, pz, vx, vy, vz, lag * 1000))

        # 朝机械臂那一面 + 间距
        off = self.face_half + self.standoff
        target = (px - off, py, pz)
        self.get_logger().info(
            "目标点（估计面外 %.3fm）=(%.4f, %.4f, %.4f)" % (off, *target))

        q_goal = self._ik(target, list(self.pos))
        if q_goal is None:
            self.get_logger().error("IK 失败")
            return
        self.get_logger().info("IK 成功，开始运动 ...")

        # 闭环补正：JTC 经常"报成功但没走到位"，用实测末端修正目标点再走一遍
        aim = list(target)
        ee = None
        for attempt in range(1, self.max_attempts + 1):
            q_goal = self._ik(aim, list(self.pos))
            if q_goal is None:
                self.get_logger().error("第 %d 次 IK 失败" % attempt)
                return
            if not self._move(q_goal):
                self.get_logger().error("第 %d 次轨迹执行失败" % attempt)
                return
            ee = self._fk_xyz(self.pos)
            if ee is None:
                self.get_logger().warn("拿不到末端位置")
                return
            err = math.dist(ee, target)
            self.get_logger().info(
                "  第 %d 次: 实际=(%.4f, %.4f, %.4f)  误差=%.1f mm"
                % (attempt, *ee, err * 1000))
            if err < 0.005:
                break
            # 把残差补到目标点上再来一次
            aim = [aim[i] + (target[i] - ee[i]) for i in range(3)]

        err = math.dist(ee, target)
        self.get_logger().info(
            "最终: 实际末端=(%.4f, %.4f, %.4f)  目标=(%.4f, %.4f, %.4f)  误差=%.1f mm"
            % (*ee, *target, err * 1000))
        face_dist = math.dist(ee, (px, py, pz)) - self.face_half
        self.get_logger().info(
            "末端到估计表面的距离 = %.1f mm（期望 %.1f mm）"
            % (face_dist * 1000, self.standoff * 1000))


def main(args=None):
    rclpy.init(args=args)
    node = ReachCube()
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
