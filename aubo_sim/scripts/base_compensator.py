#!/usr/bin/env python3
"""底座补偿 v3：带"跟随-补偿"两段式 + 底座位姿预测。

运行分三段
----------
1. 稳定段 (settle_sec)  ：五次平滑轨迹移动到 ready_pose，等位置、速度稳定
2. 跟随段 (hold_sec)    ：可选对照演示，默认 0 秒；锁住机械臂关节跟随平台
                          （此时末端误差 = 平台运动幅度，用来做对照）
3. 补偿段 (engage_sec)   ：从跟随平台平滑过渡到世界系目标，默认 5 秒

补偿律
------
  T_world_base  <- 用 /joint_states 里平台 3 个关节角做正解（不走 TF）
  T_base_target = inv(T_world_base) * T_world_target
  e   = [位置误差; 姿态误差]（base 系）
  qdot = J^T (J J^T + λ²I)^-1 (K·e + v_target)
  q_cmd = q_at_execution + qdot / K_servo

预测
----
  state_source=imu 使用 /base/state 的融合估计；truth 为延迟真值对照。
  ridge / ridge_nn / kalman / poly 只接收已经到达的测量，自动补偿测量年龄、
  命令延迟和控制器调度；predict_horizon_ms 表示额外提前量。

参数
----
  enable, sensor_delay_ms, cmd_delay_ms, rate,
  ready_pose, settle_sec, hold_sec,
  use_prediction, predict_horizon_ms, predict_method
"""

import xml.etree.ElementTree as ET
from collections import deque

import PyKDL
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String
from motion_models import RidgeVAR


def frame_from(xyz, rpy):
    return PyKDL.Frame(PyKDL.Rotation.RPY(*rpy), PyKDL.Vector(*xyz))


def parse_urdf(text):
    root = ET.fromstring(text)
    out = {}
    for j in root.findall("joint"):
        child = j.find("child").get("link")
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz") if o is not None else "0 0 0").split()]
        rpy = [float(v) for v in (o.get("rpy") if o is not None else "0 0 0").split()]
        a = j.find("axis")
        ax = [float(v) for v in (a.get("xyz") if a is not None else "0 0 1").split()]
        out[child] = (j.get("name"), j.find("parent").get("link"), xyz, rpy, ax, j.get("type"))
    return out


def chain_between(joints, base, tip):
    seq, link = [], tip
    while link != base:
        seq.append(joints[link])
        link = joints[link][1]
    seq.reverse()
    chain = PyKDL.Chain()
    names = []
    for name, _p, xyz, rpy, ax, typ in seq:
        origin = frame_from(xyz, rpy)
        if typ == "fixed":
            joint = PyKDL.Joint(name, PyKDL.Joint.Fixed)
        else:
            # URDF stores the axis in the joint frame. KDL's joint motion is
            # applied before the zero-position segment frame in the parent frame.
            axis = origin.M * PyKDL.Vector(*ax)
            kind = PyKDL.Joint.TransAxis if typ == "prismatic" else PyKDL.Joint.RotAxis
            joint = PyKDL.Joint(name, origin.p, axis, kind)
        chain.addSegment(PyKDL.Segment(name, joint, origin))
        if typ != "fixed":
            names.append(name)
    return chain, names


class Kf1D:
    """一维匀速卡尔曼：状态 [p, v]。"""

    def __init__(self, q=1e-5, r=1e-6):
        self.x = np.zeros(2)
        self.P = np.eye(2) * 1e-3
        self.q, self.r = q, r
        self.ready = False

    def update(self, z, dt):
        F = np.array([[1.0, dt], [0.0, 1.0]])
        H = np.array([[1.0, 0.0]])
        Q = np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]]) * self.q
        if not self.ready:
            self.x = np.array([z, 0.0])
            self.ready = True
            return
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        y = z - self.x[0]
        S = self.P[0, 0] + self.r
        K = self.P[:, 0] / S
        self.x = self.x + K * y
        self.P = (np.eye(2) - np.outer(K, H)) @ self.P

    def predict(self, horizon):
        return self.x[0] + self.x[1] * horizon


class Compensator(Node):
    def __init__(self):
        super().__init__("base_compensator")
        self.declare_parameter("enable", True)
        self.declare_parameter("sensor_delay_ms", 0.0)
        self.declare_parameter("cmd_delay_ms", 0.0)
        self.declare_parameter("rate", 100.0)
        self.declare_parameter("ready_pose", "-0.2,-0.8,1.1,0.0,0.6,0.0")
        self.declare_parameter("settle_sec", 4.0)
        self.declare_parameter("hold_sec", 0.0)
        self.declare_parameter("engage_sec", 5.0)
        self.declare_parameter("use_prediction", False)
        self.declare_parameter("predict_horizon_ms", 0.0)
        self.declare_parameter("predict_method", "kalman")
        self.declare_parameter("residual_model_path", "")
        self.declare_parameter("state_source", "truth")
        self.declare_parameter("state_timeout_ms", 500.0)
        self.declare_parameter("servo_rate", 10.0)
        self.declare_parameter("controller_delay_ms", 10.0)
        self.declare_parameter("control_method", "jacobian")
        self.declare_parameter("mpc_steps", 10)
        self.declare_parameter("mpc_step_sec", 0.02)
        self.declare_parameter("mpc_acceleration", 10.0)

        self.enable = bool(self.get_parameter("enable").value)
        self.sensor_delay = float(self.get_parameter("sensor_delay_ms").value) / 1000.0
        self.cmd_delay = float(self.get_parameter("cmd_delay_ms").value) / 1000.0
        self.rate = max(float(self.get_parameter("rate").value), 10.0)
        self.settle = float(self.get_parameter("settle_sec").value)
        self.hold = float(self.get_parameter("hold_sec").value)
        self.engage = max(0.,float(self.get_parameter('engage_sec').value))
        self.use_pred = bool(self.get_parameter("use_prediction").value)
        self.horizon = max(0., self.get_parameter("predict_horizon_ms").value) / 1000.0
        self.servo_rate = self.get_parameter("servo_rate").value
        self.controller_delay = self.get_parameter("controller_delay_ms").value / 1000.0
        if self.servo_rate <= 0. or self.controller_delay < 0.:
            raise ValueError('servo_rate must be positive and controller_delay_ms nonnegative')
        self.predict_method = self.get_parameter("predict_method").value
        self.state_source = self.get_parameter("state_source").value
        if self.state_source not in ('truth', 'imu') or self.predict_method not in ('ridge', 'ridge_nn', 'kalman', 'poly'):
            raise ValueError('Unsupported state_source or predict_method')
        self.state_timeout = self.get_parameter('state_timeout_ms').value / 1000.
        self.observed = deque(maxlen=1000)
        self.truth_samples = deque(maxlen=1000)
        self.last_observed_t = None
        self.ridge = RidgeVAR()
        self.control_method = self.get_parameter('control_method').value
        if self.control_method not in ('jacobian','mpc'):
            raise ValueError('control_method must be jacobian or mpc')
        self.mpc = None
        if self.control_method == 'mpc':
            if self.predict_method != 'ridge' or not self.use_pred:
                raise ValueError('MPC requires use_prediction=true and predict_method=ridge')
            from mpc_controller import MotionMPC
            self.mpc = MotionMPC(self.get_parameter('mpc_steps').value,
                                 self.get_parameter('mpc_step_sec').value,
                                 self.get_parameter('mpc_acceleration').value)
        if self.predict_method == 'ridge_nn':
            from residual_predictor import ResidualPredictor
            model_path = self.get_parameter('residual_model_path').value
            try:
                self.ridge = ResidualPredictor(model_path)
                self.get_logger().info(f'Loaded residual MLP model: {model_path}')
            except (OSError, ValueError, KeyError) as exc:
                self.get_logger().warning(f'Residual model unavailable, using ridge: {exc}')
        raw = self.get_parameter("ready_pose").value
        self.ready = [float(v) for v in raw.split(",")] if raw else None

        self.platform_chain = self.platform_names = None
        self.arm_chain = self.arm_names = None
        self.fk_platform = self.fk_arm = self.jac_solver = None
        self.arm_limits = None

        self.q = {}
        self.q_velocity = {}
        self.arm_stamp = None
        self.target = None
        self.cmd_queue = deque()
        self.kfs = None
        self.prev_target = None
        self.prev_t = 0.0
        self.t_capture = None
        self.engage_anchor = None
        self.startup_t = None
        self.startup_q = None
        self.ready_since = None
        self.t0 = self.get_clock().now()
        self.last_log = self.t0

        self.pub_cmd = self.create_publisher(Float64MultiArray, "/arm_controller/commands", 10)
        self.pub_err = self.create_publisher(Float64MultiArray, "/compensation/error", 10)
        self.pub_tracking = self.create_publisher(Float64MultiArray, "/compensation/tracking", 10)
        self.pub_mpc = self.create_publisher(Float64MultiArray, '/compensation/mpc', 10)
        self.pub_engagement = self.create_publisher(Float64MultiArray,'/compensation/engagement',10)

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub_ready = self.create_publisher(Bool, '/compensation/ready', qos)
        self.pub_ready.publish(Bool(data=False))
        self.create_subscription(String, "/robot_description", self.on_desc, qos)
        self.create_subscription(JointState, "/joint_states", self.on_js, 50)
        self.create_subscription(JointState, "/base/state", self.on_state, 50)
        self.create_timer(1.0 / self.rate, self.tick)

        self.get_logger().info(
            f"compensator: control={self.control_method} enable={self.enable} sd={self.sensor_delay*1000:.0f}ms "
            f"cd={self.cmd_delay*1000:.0f}ms settle={self.settle}s hold={self.hold}s engage={self.engage}s "
            f"predict={self.use_pred}({self.predict_method}, {self.horizon*1000:.0f}ms)")

    # ---------- 回调 ----------
    def on_desc(self, msg):
        if self.arm_chain is not None:
            return
        try:
            joints = parse_urdf(msg.data)
            self.platform_chain, self.platform_names = chain_between(joints, "world", "base_link")
            self.arm_chain, self.arm_names = chain_between(joints, "base_link", "tool0")
            elements = {j.get('name'): j for j in ET.fromstring(msg.data).findall('joint')}
            self.arm_limits = []
            for name in self.arm_names:
                limit = elements[name].find('limit')
                self.arm_limits.append((float(limit.get('lower', '-inf')),
                                        float(limit.get('upper', 'inf')),
                                        float(limit.get('velocity', '1'))))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"build chain failed: {exc}")
            return
        self.fk_platform = PyKDL.ChainFkSolverPos_recursive(self.platform_chain)
        self.fk_arm = PyKDL.ChainFkSolverPos_recursive(self.arm_chain)
        self.jac_solver = PyKDL.ChainJntToJacSolver(self.arm_chain)
        self.kfs = [Kf1D() for _ in self.platform_names]
        self.get_logger().info(f"platform={self.platform_names} arm={self.arm_names}")

    def on_js(self, msg):
        if self.arm_chain is None:
            return
        for n, p in zip(msg.name, msg.position):
            self.q[n] = p
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if all(n in msg.name for n in self.arm_names):
            self.arm_stamp = t
            self.q_velocity = dict(zip(msg.name, msg.velocity))
        if all(n in msg.name for n in self.platform_names):
            if self.state_source == 'truth':
                self.truth_samples.append((t, self.plat_q()))

    def on_state(self, msg):
        if self.state_source != 'imu' or self.platform_names is None:
            return
        values = dict(zip(msg.name, msg.position))
        if all(n in values for n in self.platform_names):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.observe(t, [values[n] for n in self.platform_names])

    def observe(self, t, values):
        if self.last_observed_t is not None and t <= self.last_observed_t:
            return
        dt = 1./self.rate if self.last_observed_t is None else t-self.last_observed_t
        self.last_observed_t = t
        self.observed.append((t, values))
        if self.use_pred and self.predict_method in ('ridge', 'ridge_nn'):
            self.ridge.update(t, values)
        elif self.use_pred and self.predict_method == 'kalman':
            for kf, value in zip(self.kfs, values):
                kf.update(value, dt)

    # ---------- 工具 ----------
    def plat_q(self):
        return [self.q.get(n, 0.0) for n in self.platform_names]

    def arm_q(self):
        return [self.q.get(n, 0.0) for n in self.arm_names]

    def fk(self, solver, n, q_list):
        arr = PyKDL.JntArray(n)
        for i, v in enumerate(q_list):
            arr[i] = float(v)
        f = PyKDL.Frame()
        solver.JntToCart(arr, f)
        return f

    def predicted_plat(self, horizon):
        """Predict platform coordinates from the latest delivered observation."""
        if not self.kfs:
            return self.plat_q()
        if self.predict_method in ('ridge', 'ridge_nn'):
            return self.ridge.predict(horizon).tolist()
        vals = []
        for i in range(len(self.kfs)):
            if self.predict_method == "poly":
                ts = [p[0] for p in self.observed][-15:]
                qs = [p[1][i] for p in self.observed][-15:]
                if len(ts) >= 6:
                    ts = np.array(ts) - ts[0]
                    coef = np.polyfit(ts, np.array(qs), 2)
                    vals.append(float(np.polyval(coef, ts[-1] + horizon)))
                else:
                    vals.append(float(qs[-1]) if qs else 0.0)
            else:
                vals.append(self.kfs[i].predict(horizon))
        return vals

    def predicted_target(self, horizon):
        q_base = self.predicted_plat(horizon)
        full_target = self.fk(self.fk_platform, len(q_base), q_base).Inverse() * self.target
        return self.transition_target(full_target,self.last_observed_t+horizon)

    def engagement(self, when):
        if self.engage == 0.:
            return 1.
        fraction = np.clip((when-self.t_capture-self.hold)/self.engage,0.,1.)
        return float(fraction**3*(10.-15.*fraction+6.*fraction**2))

    def transition_target(self, full_target, when):
        blend = self.engagement(when)
        anchor = self.engage_anchor
        position = anchor.p + blend*(full_target.p-anchor.p)
        rotation = (anchor.M.Inverse()*full_target.M).GetRot()
        angle = rotation.Norm()
        orientation = anchor.M
        if angle > 1e-10:
            orientation = anchor.M*PyKDL.Rotation.Rot(rotation/angle,blend*angle)
        return PyKDL.Frame(orientation,position)

    # ---------- 主循环 ----------
    def tick(self):
        if self.arm_chain is None or self.arm_stamp is None:
            return

        now = self.get_clock().now()
        t = now.nanoseconds / 1e9

        q_plat = self.plat_q()
        q_arm = self.arm_q()
        # Only delivered measurements may enter any prediction model.
        if self.state_source == 'truth':
            while self.truth_samples and self.truth_samples[0][0] <= t-self.sensor_delay:
                sample_t, values = self.truth_samples.popleft()
                self.observe(sample_t, values)
        if not self.observed or t-self.last_observed_t > self.state_timeout:
            self.cmd_queue.clear()
            self.prev_target = None
            return

        T_world_base = self.fk(self.fk_platform, len(q_plat), q_plat)
        T_world_tool = T_world_base * self.fk(self.fk_arm, len(q_arm), q_arm)
        err = None if self.target is None else (T_world_tool.p - self.target.p)

        # 1) 稳定段
        if self.target is None:
            if self.ready and len(self.ready) == len(q_arm):
                if self.startup_t is None:
                    self.startup_t = t
                    self.startup_q = np.asarray(q_arm)
                    speeds = np.array([limit[2] for limit in self.arm_limits])
                    # Maximum derivative of the quintic blend is 1.875 / duration.
                    travel_time = np.max(1.875*np.abs(np.asarray(self.ready)-self.startup_q)/speeds)
                    self.startup_duration = max(self.settle,float(travel_time),0.5)
                fraction = np.clip((t-self.startup_t)/self.startup_duration,0.,1.)
                blend = fraction**3*(10.-15.*fraction+6.*fraction**2)
                command = self.startup_q+blend*(np.asarray(self.ready)-self.startup_q)
                self.cmd_queue.append((t,command.tolist()))
                reached = fraction >= 1. and max(abs(a-b) for a,b in zip(q_arm,self.ready)) < .003
                reached = reached and max(abs(self.q_velocity.get(name,0.)) for name in self.arm_names) < .01
            else:
                reached = True
            if not reached:
                self.ready_since = None
            elif self.ready_since is None:
                self.ready_since = t
            if self.ready_since is not None and t-self.ready_since >= .25:
                self.target = T_world_tool
                self.t_capture = t
                self.engage_anchor = self.fk(self.fk_arm,len(q_arm),q_arm)
                self.pub_ready.publish(Bool(data=True))
                p = self.target.p
                self.get_logger().info(f"target captured at {p.x():.3f} {p.y():.3f} {p.z():.3f}")
            self.flush(t)
            return

        # 2) 跟随段：关节锁死，整条臂跟着平台飘
        if self.t_capture is not None and (t - self.t_capture) < self.hold:
            if self.ready and len(self.ready) == len(q_arm):
                self.cmd_queue.append((t, list(self.ready)))
            self.publish_err(err)
            self.flush(t)
            if (now - self.last_log).nanoseconds > 1_000_000_000:
                self.get_logger().info(f"[跟随] tool error = {err.Norm()*1000:.2f} mm")
                self.last_log = now
            return

        # 3) 补偿段
        self.publish_err(err)
        self.pub_engagement.publish(Float64MultiArray(data=[self.engagement(t)]))

        if self.enable:
            execution_lead = self.cmd_delay + self.controller_delay
            if self.use_pred:
                horizon = max(0., t-self.last_observed_t) + execution_lead + self.horizon
                T_base_target = self.predicted_target(horizon)
                # Differentiate the same forecast so a model refit doesn't appear as motion.
                left = max(0., horizon - 0.02)
                right = horizon + 0.02
                target_velocity = PyKDL.diff(self.predicted_target(left),
                                             self.predicted_target(right), right-left)
            else:
                q_base = self.observed[-1][1]
                full_target = self.fk(self.fk_platform, len(q_base), q_base).Inverse() * self.target
                T_base_target = self.transition_target(full_target,t+execution_lead)
                target_velocity = PyKDL.Twist.Zero()
                if self.prev_target is not None and self.last_observed_t > self.prev_t:
                    target_velocity = PyKDL.diff(self.prev_target, T_base_target,
                                                 self.last_observed_t-self.prev_t)
                self.prev_target = T_base_target
                self.prev_t = self.last_observed_t

            n = len(q_arm)
            lead = max(0., t-self.arm_stamp) + execution_lead
            q_execution = []
            for i, (lower, upper, speed) in enumerate(self.arm_limits):
                velocity = np.clip(self.q_velocity.get(self.arm_names[i], 0.), -speed, speed)
                q_execution.append(float(np.clip(q_arm[i] + velocity*lead, lower, upper)))
            q_arr = PyKDL.JntArray(n)
            for i, v in enumerate(q_execution):
                q_arr[i] = float(v)
            jac = PyKDL.Jacobian(n)
            self.jac_solver.JntToJac(q_arr, jac)
            J = np.array([[jac[r, c] for c in range(n)] for r in range(6)])

            T_cur = self.fk(self.fk_arm, n, q_execution)
            e_p = T_base_target.p - T_cur.p
            e_r = PyKDL.Vector(*((T_base_target.M * T_cur.M.Inverse()).GetRot()))
            e = np.array([e_p.x(), e_p.y(), e_p.z(), e_r.x(), e_r.y(), e_r.z()])

            lam = 0.05
            JJt = J @ J.T + (lam ** 2) * np.eye(6)
            velocity = np.array([target_velocity[i] for i in range(6)])
            joint_velocity = J.T @ np.linalg.solve(JJt, 10.0*e + velocity)
            if self.mpc is not None:
                errors = []
                for index in range(self.mpc.steps):
                    future_target = self.predicted_target(horizon+(index+1)*self.mpc.step)
                    delta = PyKDL.diff(T_cur,future_target)
                    errors.append([delta[i] for i in range(6)])
                measured_velocity = np.array([self.q_velocity.get(name,0.) for name in self.arm_names])
                optimal = self.mpc.solve(J,np.array(errors),np.array(q_execution),
                                         measured_velocity,np.array(self.arm_limits),1./self.rate)
                self.pub_mpc.publish(Float64MultiArray(data=self.mpc.diagnostics))
                if optimal is not None:
                    joint_velocity = optimal
            q_cmd = []
            limited = False
            for i, (lower, upper, speed) in enumerate(self.arm_limits):
                # Gazebo's position servo maps position error to velocity via K_servo.
                # Bound the offset against the measured position as well as joint travel.
                desired_speed = np.clip(joint_velocity[i], -speed, speed)
                requested = q_execution[i] + desired_speed / self.servo_rate
                offset_limit = speed / self.servo_rate
                command = np.clip(requested, max(lower, q_arm[i]-offset_limit),
                                  min(upper, q_arm[i]+offset_limit))
                limited |= abs(joint_velocity[i]) > speed or abs(command-requested) > 1e-9
                q_cmd.append(float(command))
            self.cmd_queue.append((t, q_cmd))
            attitude_error = (self.target.M * T_world_tool.M.Inverse()).GetRot().Norm()
            tracking = Float64MultiArray(data=[attitude_error, float(limited)])
            self.pub_tracking.publish(tracking)

        self.flush(t)

        if (now - self.last_log).nanoseconds > 1_000_000_000:
            in_hold = (self.t_capture is not None and (t - self.t_capture) < self.hold)
            phase = "跟随" if in_hold else "补偿"
            self.get_logger().info(f"[{phase}] tool error = {err.Norm()*1000:.2f} mm")
            self.last_log = now

    def publish_err(self, err):
        if err is None:
            return
        e = Float64MultiArray()
        e.data = [err.x(), err.y(), err.z(), err.Norm()]
        self.pub_err.publish(e)

    def flush(self, t):
        q_cmd = None
        while self.cmd_queue and (t - self.cmd_queue[0][0]) + 1e-9 >= self.cmd_delay:
            _, q_cmd = self.cmd_queue.popleft()
        if q_cmd is not None:
            m = Float64MultiArray()
            m.data = [float(v) for v in q_cmd]
            self.pub_cmd.publish(m)


def main():
    rclpy.init()
    node = Compensator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
