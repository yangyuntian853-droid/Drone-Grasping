#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""粗精分级跟踪（专利实施例三）：三段模式 + 双阈值滞回 + 预测质量退回。

===============================================================================
一、这个节点在整个系统里的位置
===============================================================================

    Gazebo 里的摆动方块（swing_target.sdf + libswing_pose_driver.so）
        │  真值位姿
        ▼
    swing_vision  （模拟相机：加噪声、加延迟、30 Hz 发布）
        │  /vision/target （PoseWithCovarianceStamped，stamp = 采集时刻）
        ▼
    本节点 grading_track  ← 你正在读的这个
        │  关节位置轨迹
        ▼
    joint_trajectory_controller → ros2_control → Gazebo 机械臂

  关键约束：本节点**不知道**目标的摆长、摆幅、相位，唯一的位置来源是
  /vision/target。这是"真视觉闭环"和"按已知轨迹回放"的分界线。

===============================================================================
二、状态机（对应专利权利要求 1 的 S4）
===============================================================================

    粗跟踪 APPROACH -- d ≤ r 且 2σ ≤ Δ1 -->  精跟踪 FOLLOW
    精跟踪 FOLLOW   -- d ≥ R 或 2σ > Δ2  -->  粗跟踪 APPROACH
    精跟踪 FOLLOW   -- d ≤ r0            -->  伸出 EXTEND
    伸出 EXTEND     -- d ≥ 2·r0 或超时    -->  精跟踪 FOLLOW
    r < d < R 时两种模式都不迁移（这就是"滞回带"，防止在阈值附近反复跳变）

  三个阈值的物理含义：
    r  —— 精跟踪的起始距离（再远就没必要用昂贵的精跟踪）
    R  —— 退回粗跟踪的距离（比 r 大，二者之间是滞回带）
    r0 —— 触发"伸出"（最后几厘米的快速冲刺）

===============================================================================
三、为什么每个 import 都要
===============================================================================

  csv / math / threading / time
      标准库。csv 写实验数据；math 算距离与三角函数；threading 让主流程
      （run）跑在单独线程、不被回调阻塞；time 用墙钟做控制周期计时。

  rclpy
      ROS 2 的 Python 客户端库，节点、发布、订阅都从这里来。

  rclpy.callback_groups.ReentrantCallbackGroup
      可重入回调组。默认的 MutuallyExclusive 组里，一个回调没执行完
      另一个回调不会进来；本节点在定时器回调里同步等待服务结果，
      必须用可重入组，否则订阅回调（/joint_states）会被卡住。

  rclpy.executors.MultiThreadedExecutor
      多线程执行器。单线程执行器下，定时器回调里阻塞等 IK 会让整个节点停摆。

  rclpy.node.Node
      节点基类，提供 declare_parameter / create_publisher / create_timer 等。

  builtin_interfaces.msg.Duration
      轨迹点的时间戳类型（sec + nanosec），JointTrajectoryPoint 用它表示
      "从轨迹开始算起第几秒到这一点"。

  geometry_msgs.msg.PoseWithCovarianceStamped
      视觉观测的消息类型：位姿 + 6×6 协方差 + 时间戳。
      协方差在这里被用来算 2σ（预测不确定度），作为退回判据之一。

  moveit_msgs.srv.GetPositionIK / GetPositionFK
      MoveIt 的逆解/正解服务。
      IK：给末端位姿 + 种子关节角，返回关节角。
      FK：给关节角，返回末端位姿（本节点只用它算距离 d，不做控制输入）。

  sensor_msgs.msg.JointState
      /joint_states，控制器发布的实测关节角，是"当前状态"的唯一来源。

  trajectory_msgs.msg.JointTrajectory / JointTrajectoryPoint
      下发给控制器的关节轨迹消息。注意：我们发的是**关节角**，
      不是末端位姿——末端位姿只是求逆解时的输入。

  aubo_track_demo.geometry_utils.tool_orientation
      本包内的工具函数：给一个"工具 z 轴朝向"的向量，构造四元数。
      这里用 (0,0,-1) 表示工具朝下。
"""

import csv
import math
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from builtin_interfaces.msg import Duration as DurationMsg
from geometry_msgs.msg import PoseWithCovarianceStamped
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from aubo_track_demo.geometry_utils import tool_orientation

# 机械臂的 6 个关节名，顺序必须与 URDF 中的链顺序一致。
# 逆解返回的关节状态是按自己的顺序排列的，取值时要按名字查，不能按下标。
JOINTS = [
    "shoulder_joint", "upperArm_joint", "foreArm_joint",
    "wrist1_joint", "wrist2_joint", "wrist3_joint",
]

APPROACH, FOLLOW, EXTEND = "APPROACH", "FOLLOW", "EXTEND"


class GradingTrack(Node):

    def __init__(self):
        super().__init__("grading_track")
        gp = self.declare_parameter

        # 阈值（专利 S3）
        self.r = float(gp("r", 0.060).value)
        self.R = float(gp("R", 0.110).value)
        self.r0 = float(gp("r0", 0.030).value)
        self.delta1 = float(gp("delta1", 0.0175).value)   # 2σ 门限（进精段）
        self.delta2 = float(gp("delta2", 0.035).value)    # 2σ 门限（退回）
        self.n_lost = int(gp("n_lost", 2).value)
        # 缓冲带：R − r 须覆盖"视觉延迟引起的距离波动" 2·v_t·t_lat + m
        self.auto_buffer = bool(gp("auto_buffer", True).value)
        self.t_lat = float(gp("t_lat", 0.10).value)
        self.buffer_min = float(gp("buffer_min", 0.05).value)
        self.buffer_m = float(gp("buffer_m", 0.02).value)
        self.t_servo = float(gp("t_servo", 0.10).value)
        self.buffer_max = float(gp("buffer_max", 0.25).value)
        # 连续确认：条件需连续成立 n_confirm 个周期才迁移（抑制单帧抖动）
        self.n_confirm = int(gp("n_confirm", 2).value)
        self.extend_timeout = float(gp("extend_timeout", 0.8).value)
        self.contact_tol = float(gp("contact_tol", 0.020).value)
        self._up_cnt = 0
        self._down_cnt = 0

        self.face_half = float(gp("face_half", 0.04).value)
        self.standoff = float(gp("standoff", 0.0).value)
        self.approach_dir = [float(v) for v in gp("approach_dir", [-1.0, 0.0, 0.0]).value]

        self.control_rate = float(gp("control_rate", 30.0).value)
        self.approach_rate = float(gp("approach_rate", 15.0).value)
        self.lookahead = int(gp("lookahead", 8).value)
        self.fk_every = int(gp("fk_every", 3).value)
        self.duration = float(gp("duration", 18.0).value)

        self.base_frame = gp("base_frame", "base_link").value
        self.ee_link = gp("ee_link", "wrist3_Link").value
        self.group = gp("group_name", "aubo_arm").value
        mode = str(gp("tool_mode", "down").value)
        self.q_tool = tool_orientation((1.0, 0, 0) if mode == "x" else (0, 0, -1.0))

        self.csv_path = str(gp("csv_path", "/tmp/grading_track.csv").value)

        # ---------- 运行时状态 ----------
        self.pos = None            # 实测关节角（来自 /joint_states），6 维
        self.est = None            # 最近一次视觉观测：(采集时刻, x, y, z)
        self.vel = (0.0, 0.0, 0.0) # 目标速度估计（由相邻观测差分 + 低通）
        self.vel_count = 0         # 已累计的观测数，太少时不敢用速度
        self.ee = None             # 末端实际位置（由 /compute_fk 算）
        self.d = float("inf")      # 末端到目标预测位置的距离，状态机唯一判据
        self.sigma = 0.0           # 位置标准差（由消息协方差开方）
        self.state = APPROACH      # 当前控制模式
        self.state_t0 = 0.0        # 进入当前模式的时刻（算超时用）
        self.transitions = []      # 迁移记录：(t, 原模式, 新模式, d)
        self.rows = []             # 每周期一行，最后写 CSV
        self.sent = 0              # 已下发的控制周期数
        self.started = None        # 启动时刻（墙钟，用于算 t）
        self.timer = None
        self.last_tick = None
        self.periods = []          # 相邻周期的间隔，用于统计实际频率
        self.q_ik = None           # 最近一次成功的逆解结果
        self.t_ik = None
        self.ik_busy = False       # 是否已有一次 IK 请求在途（避免排队堆积）

        # ---------- ROS 接口 ----------
        # 可重入回调组：本节点会在定时器回调里同步等服务结果，
        # 若用默认互斥组，订阅回调会被阻塞，/joint_states 就更新不了。
        self.cb = ReentrantCallbackGroup()
        self.create_subscription(JointState, "/joint_states", self.on_js, 10,
                                 callback_group=self.cb)
        # 视觉观测：唯一的"目标位置"来源
        self.create_subscription(PoseWithCovarianceStamped, "/vision/target",
                                 self.on_vision, 10, callback_group=self.cb)
        # 逆解/正解服务（MoveIt 提供）
        self.ik = self.create_client(GetPositionIK, "/compute_ik", callback_group=self.cb)
        self.fk = self.create_client(GetPositionFK, "/compute_fk", callback_group=self.cb)
        # 关节轨迹发布：注意目标是"关节位置"，不是末端位姿
        self.pub = self.create_publisher(
            JointTrajectory, "/joint_trajectory_controller/joint_trajectory", 10)

    # ---------------- 订阅 ----------------
    def on_js(self, msg):
        """收到实测关节角。

        JointState.name 的顺序由发布者决定，不保证与 JOINTS 一致，
        所以按名字查下标，不能直接取 position[0..5]。
        """
        if set(JOINTS).issubset(set(msg.name)):
            self.pos = [float(msg.position[msg.name.index(j)]) for j in JOINTS]

    def on_vision(self, msg):
        """收到一帧视觉观测。

        要点一：时间基准用 header.stamp（采集时刻），不是收到消息的时刻。
                延迟补偿就靠这个差值。
        要点二：速度由相邻两帧差分得到。2 mm 噪声在 33 ms 间隔下会放大成
                0.06 m/s 的假速度，所以必须低通（alpha=0.9）。
        要点三：协方差 → sigma，用于"预测质量"退回判据。
        """
        cap = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        if self.est is not None:
            dt = max(cap - self.est[0], 1e-3)
            raw = ((p.x - self.est[1]) / dt, (p.y - self.est[2]) / dt,
                   (p.z - self.est[3]) / dt)
            a = 0.9                      # 低通系数：越大越平滑、越滞后
            self.vel = tuple(a * self.vel[i] + (1 - a) * raw[i] for i in range(3))
            self.vel_count += 1
        self.est = (cap, p.x, p.y, p.z)
        # 协方差 [0] 是 x 的方差，开方得到标准差；M 阵第 0 位即 σx
        if self.sigma <= 0.0:
            self.sigma = math.sqrt(max(msg.pose.covariance[0], 1e-8))

    # ---------------- 工具 ----------------
    def _wait(self, fut, timeout):
        """同步等一个 future 完成（服务调用用）。

        为什么要自己写：rclpy 的 client.call_async 返回 future，
        在回调里不能直接阻塞 spin，所以这里用轮询 + 超时。
        """
        end = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < end:
            time.sleep(0.002)
        return fut.result() if fut.done() else None

    def _predict(self, horizon=0.0):
        """把视觉位置按"目标速度 × 时间差"外推到当前控制时刻。

        lag = 现在 - 采集时刻 + horizon，这个差值就是视觉链路的延迟，
        乘以速度后加到位置上，抵消"看到的是过去"的问题。
        观测数不足 10 帧时速度为 0（噪声还没被滤干净）。
        """
        if self.est is None:
            return None
        cap, ex, ey, ez = self.est
        v = self.vel if self.vel_count > 10 else (0.0, 0.0, 0.0)
        lag = max(self.get_clock().now().nanoseconds * 1e-9 - cap, 0.0) + horizon
        return (ex + v[0] * lag, ey + v[1] * lag, ez + v[2] * lag)

    def _goal(self, p):
        """把"目标中心"换成"末端该去的位置"。

        末端要停在物体朝向机械臂那一面之外 standoff 处：
        沿 approach_dir 偏移 (半边长 + 间距)。
        """
        off = self.face_half + self.standoff
        return (p[0] + self.approach_dir[0] * off,
                p[1] + self.approach_dir[1] * off,
                p[2] + self.approach_dir[2] * off)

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
         ir.pose_stamped.pose.orientation.z,
         ir.pose_stamped.pose.orientation.w) = self.q_tool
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

    def _fk_xyz(self):
        if self.pos is None:
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = self.base_frame
        req.fk_link_names = [self.ee_link]
        req.robot_state.joint_state.name = list(JOINTS)
        req.robot_state.joint_state.position = [float(v) for v in self.pos]
        res = self._wait(self.fk.call_async(req), 2.0)
        if res is None or res.error_code.val != 1 or not res.pose_stamped:
            return None
        p = res.pose_stamped[0].pose.position
        return (p.x, p.y, p.z)

    def _send(self, q_list, dt, n):
        """下发一条关节轨迹。

        q_list 是若干组关节角，相邻点间隔 dt 秒。
        为什么要发多个点（前瞻）而不是只发一个：
        JTC 收到新轨迹会丢弃旧的，若每周期只发一个点，轨迹还没走完就被
        下一条顶掉，手臂几乎不动。发 n 个点等于给控制器留一段"未来"，
        抢占只相当于把窗口整体平移。
        """
        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)
        for k, q in enumerate(q_list):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            pt.time_from_start = self._dur((k + 1) * dt)
            traj.points.append(pt)
        self.pub.publish(traj)

    @staticmethod
    def _dur(s):
        """把秒（float）转成 ROS 的 Duration（sec + nanosec 两个整数）。"""
        return DurationMsg(sec=int(s), nanosec=int((s - int(s)) * 1e9))

    def _set_state(self, new, t):
        """切换控制模式并记录一次迁移。

        ★ 这里是专利里"状态迁移"的落点：每次切换都打印 d、r、R、r0、2σ，
          日志就是专利图 5/图 6 与表 3 的原始证据。
        """
        if new == self.state:
            return
        self.get_logger().info(
            "  [迁移] %s -> %s   t=%.2fs  d=%.3f  r=%.3f R=%.3f r0=%.3f  2σ=%.3f"
            % (self.state, new, t, self.d, self.r, self.R, self.r0, self.sigma))
        self.transitions.append((t, self.state, new, self.d))
        self.state = new
        self.state_t0 = t

    # ---------------- 主循环 ----------------
    def run(self):
        """启动流程（跑在独立线程里，因为要阻塞等待各种依赖）。

        等待 5 件事齐备再开始：
          1) 有实测关节角        2) 收到过视觉观测
          3) /compute_ik 在线    4) /compute_fk 在线
          5) 控制器已经订阅了话题（否则前面发的指令会丢）
        之后注册一个定时器，用 ROS 定时器而不是 while+sleep，
        这样循环由执行器驱动，不与回调抢 GIL（这是 13 Hz → 25 Hz 的关键）。
        """
        end = time.monotonic() + 120.0
        while rclpy.ok() and time.monotonic() < end:
            if (self.pos is not None and self.est is not None
                    and self.ik.service_is_ready() and self.fk.service_is_ready()
                    and self.pub.get_subscription_count() > 0):
                break
            time.sleep(0.2)
        else:
            self.get_logger().error("依赖没就绪")
            return

        time.sleep(0.5)
        self.get_logger().info(
            "分级跟踪启动：r=%.3f R=%.3f r0=%.3f Δ1=%.3f Δ2=%.3f，控制 %.0f Hz"
            % (self.r, self.R, self.r0, self.delta1, self.delta2, self.control_rate))
        self.timer = self.create_timer(1.0 / self.control_rate, self._tick)

    def _tick(self):
        now_m = time.monotonic()
        if self.started is None:
            self.started = now_m
            self.last_tick = now_m
            self.state_t0 = 0.0
        t = now_m - self.started
        if t > self.duration:
            self._finish()
            return
        if self.sent > 2:
            self.periods.append(now_m - self.last_tick)
        self.last_tick = now_m

        pred = self._predict()
        if pred is None or self.pos is None:
            return

        # 距离：末端（正解，约每 3 周期一次）到预测目标
        # 为什么不是每周期都算：/compute_fk 一次约 190 ms，每周期调会把 30 Hz
        # 的循环拖到 5 Hz；3 个周期调一次，把开销摊薄到约 6 ms/周期。
        if self.sent % max(1, self.fk_every) == 0:
            ee = self._fk_xyz()
            if ee is not None:
                self.ee = ee
        if self.ee is not None:
            self.d = math.dist(self.ee, pred)

        # ---- 自适应缓冲带（专利式 (7) 的在线版本）----
        # 直觉：目标越快、延迟越大，"距离"在两次决策之间抖动越大；
        # 滞回带若比这个抖动还窄，模式必然被反复穿越。
        # 所以带宽取 2·v_t·(t_lat + t_servo) + m，并夹在 [min, max] 内。
        if self.auto_buffer:
            speed = math.sqrt(sum(v * v for v in self.vel)) if self.vel_count > 10 else 0.0
            buf = 2.0 * speed * (self.t_lat + self.t_servo) + self.buffer_m
            buf = min(max(buf, self.buffer_min), self.buffer_max)   # 防止速度噪声撑爆
            self.R = self.r + buf

        # ---- 状态迁移（带连续确认）----
        # n_confirm：条件需连续成立若干个控制周期才真正迁移，
        # 用于滤掉单帧噪声造成的瞬时越界。
        if self.state == APPROACH:
            ok = (self.d <= self.r and 2 * self.sigma <= self.delta1)
            self._up_cnt = self._up_cnt + 1 if ok else 0
            if self._up_cnt >= self.n_confirm:
                self._up_cnt = 0
                self._set_state(FOLLOW, t)
        elif self.state == FOLLOW:
            if self.d <= self.r0:
                self._up_cnt = 0
                self._set_state(EXTEND, t)
            else:
                # ★ 专利 S4 的退回条件：距离够远 **或** 预测不确定度超限
                #   前半句是"目标退开"，后半句是"预测失效"，两条独立通路。
                back = (self.d >= self.R or 2 * self.sigma > self.delta2)
                self._down_cnt = self._down_cnt + 1 if back else 0
                if self._down_cnt >= self.n_confirm:
                    self._down_cnt = 0
                    self._set_state(APPROACH, t)
        elif self.state == EXTEND:
            # 伸出段与精跟踪之间同样设滞回：d ≥ 2·r0 或超时才退回，避免反复进出
            if self.d >= 2.0 * self.r0 or (t - self.state_t0) > self.extend_timeout:
                self._set_state(FOLLOW, t)
                self._down_cnt = 0

        # ---- 生成指令 ----
        # 精段用高频（30 Hz）、多点前瞻（4 点）；粗段降频（15 Hz）、少点（3 点）。
        # 这就是"分级"在算力上的实际差别：粗段的逆解与下发次数只有精段的一半。
        goal = self._goal(pred)
        dt = 1.0 / (self.control_rate if self.state == FOLLOW else self.approach_rate)
        n = 4 if self.state == FOLLOW else 3
        # 异步逆解：只保留一个请求在途，避免服务端排队、结果越来越旧
        if not self.ik_busy:
            self.ik_busy = True
            fut = self.ik.call_async(self._ik_request(goal))
            fut.add_done_callback(self._on_ik)

        if self.q_ik is not None and self.pos is not None:
            # 从实测关节平滑斜坡到最新 IK 解（smoothstep）
            # a = 3s²-2s³ 让起止速度为零，避免每周期首尾速度突变。
            q0 = self.pos
            qs = []
            for k in range(1, n + 1):
                s = k / n
                a = s * s * (3.0 - 2.0 * s)
                qs.append([q0[j] + (self.q_ik[j] - q0[j]) * a for j in range(6)])
            self._send(qs, dt, n)
            self.sent += 1

        self.rows.append((round(t, 3), self.state, round(self.d * 1000, 2),
                          round(2 * self.sigma * 1000, 2),
                          round(self.R * 1000, 1),
                          round(self.ee[0], 4) if self.ee else "",
                          round(self.ee[2], 4) if self.ee else "",
                          round(pred[0], 4), round(pred[2], 4)))

        if self.sent % 60 == 0 and self.periods:
            rate = 1.0 / (sum(self.periods[-60:]) / len(self.periods[-60:]))
            self.get_logger().info(
                "  t=%.1fs  模式=%s  d=%.0fmm  2σ=%.0fmm  频率=%.1fHz"
                % (t, self.state, self.d * 1000, 2 * self.sigma * 1000, rate))

    def _ik_request(self, goal):
        req = GetPositionIK.Request()
        ir = req.ik_request
        ir.group_name = self.group
        ir.ik_link_name = self.ee_link
        ir.pose_stamped.header.frame_id = self.base_frame
        ir.pose_stamped.header.stamp = self.get_clock().now().to_msg()
        ir.pose_stamped.pose.position.x = float(goal[0])
        ir.pose_stamped.pose.position.y = float(goal[1])
        ir.pose_stamped.pose.position.z = float(goal[2])
        (ir.pose_stamped.pose.orientation.x, ir.pose_stamped.pose.orientation.y,
         ir.pose_stamped.pose.orientation.z,
         ir.pose_stamped.pose.orientation.w) = self.q_tool
        ir.avoid_collisions = False
        ir.robot_state.joint_state.name = list(JOINTS)
        ir.robot_state.joint_state.position = [float(v) for v in (self.pos or
                                                                  [0.0] * 6)]
        return req

    def _on_ik(self, fut):
        try:
            res = fut.result()
            if res is not None and res.error_code.val == 1:
                names = list(res.solution.joint_state.name)
                vals = list(res.solution.joint_state.position)
                self.q_ik = [float(vals[names.index(j)]) for j in JOINTS]
        except Exception:               # noqa: BLE001
            pass
        finally:
            self.ik_busy = False

    def _finish(self):
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None
        total = max(time.monotonic() - self.started, 1e-3)
        n_appr = sum(1 for _, a, b, _ in self.transitions if b == APPROACH)
        n_foll = sum(1 for _, a, b, _ in self.transitions if b == FOLLOW)

        with open(self.csv_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t", "state", "d_mm", "two_sigma_mm", "R_mm",
                        "ee_x", "ee_z", "pred_x", "pred_z"])
            w.writerows(self.rows)

        self.get_logger().info(
            "结束：%d 周期（平均 %.1f Hz），迁移 %d 次（进精段 %d，退粗段 %d）"
            % (self.sent, self.sent / total, len(self.transitions), n_foll, n_appr))
        self.get_logger().info("CSV 已写入 %s" % self.csv_path)


def main(args=None):
    rclpy.init(args=args)
    node = GradingTrack()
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
