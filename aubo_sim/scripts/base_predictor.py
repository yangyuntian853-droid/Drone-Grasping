#!/usr/bin/env python3
"""底座位姿预测：从 TF 观测 world->base_link，预测未来一段时间的位姿。

支持两种常见方法（可用参数 method 切换）：

  kalman : 每个自由度一个匀速(CV)卡尔曼滤波，状态 [p, v]，预测 p + v*Δ
  poly   : 对最近 N 个采样做二次多项式最小二乘拟合，外推 Δ 时刻的值

同时评估预测精度：对一组 horizon（默认 10/20/50/100/200 ms）分别记录预测值，
等时间到点后再用 TF 的真实值比对，输出每个 horizon 的 RMS 误差。

发布：
  /base_pose_predicted  (geometry_msgs/PoseStamped)  主 horizon 的预测位姿
  /prediction/error     (std_msgs/Float64MultiArray) 各 horizon 的当前误差(m)
"""

import math
from collections import deque

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray
import tf2_ros


def quat_to_rpy(x, y, z, w):
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def rpy_to_quat(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


class Kf1D:
    """一维匀速卡尔曼：状态 [p, v]。"""

    def __init__(self, q=1e-6, r=1e-6):
        self.x = np.zeros(2)
        self.P = np.eye(2) * 1e-3
        self.q = q
        self.r = r
        self.ready = False

    def update(self, z, dt):
        F = np.array([[1.0, dt], [0.0, 1.0]])
        H = np.array([[1.0, 0.0]])
        Q = np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]]) * self.q
        if not self.ready:
            self.x = np.array([z, 0.0])
            self.ready = True
            return self.x
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        y = z - H @ self.x
        S = H @ self.P @ H.T + self.r
        K = self.P @ H.T / S
        self.x = self.x + (K @ y).ravel()
        self.P = (np.eye(2) - K @ H) @ self.P
        return self.x

    def predict(self, horizon):
        return self.x[0] + self.x[1] * horizon


class Poly:
    """最近 N 点的二次拟合外推。"""

    def __init__(self, n=15):
        self.n = n

    def predict(self, ts, vals, horizon):
        if len(ts) < 5:
            return vals[-1] if vals else 0.0
        ts = np.asarray(list(ts)[-self.n:])
        vs = np.asarray(list(vals)[-self.n:])
        ts = ts - ts[0]
        deg = 2 if len(ts) >= 6 else 1
        coef = np.polyfit(ts, vs, deg)
        return float(np.polyval(coef, ts[-1] + horizon))


class Predictor(Node):
    def __init__(self):
        super().__init__("base_predictor")
        self.declare_parameter("method", "kalman")
        self.declare_parameter("horizon_ms", 50.0)
        self.declare_parameter("horizons_ms", "10,20,50,100,200")
        self.declare_parameter("rate", 100.0)
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("dims", "xyzrpy")

        self.method = self.get_parameter("method").value
        self.horizon = float(self.get_parameter("horizon_ms").value) / 1000.0
        self.horizons = [float(v) / 1000.0 for v in
                         self.get_parameter("horizons_ms").value.split(",")]
        self.rate = max(float(self.get_parameter("rate").value), 10.0)
        self.world = self.get_parameter("world_frame").value
        self.base = self.get_parameter("base_frame").value

        n = 6
        self.kfs = [Kf1D() for _ in range(n)]
        self.poly = Poly()
        self.hist_t = deque(maxlen=40)
        self.hist_v = [deque(maxlen=40) for _ in range(n)]

        # 待评估的预测：(到点时间, [每个 horizon 的预测向量])
        self.pending = deque()
        self.err_sum = np.zeros(len(self.horizons))
        self.err_cnt = np.zeros(len(self.horizons))
        self.last_log = self.get_clock().now()

        self.pub_pose = self.create_publisher(PoseStamped, "/base_pose_predicted", 10)
        self.pub_err = self.create_publisher(Float64MultiArray, "/prediction/error", 10)

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=20.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(
            f"base_predictor: method={self.method} horizon={self.horizon*1000:.0f}ms "
            f"eval_horizons={[h*1000 for h in self.horizons]}")

    def lookup(self, when):
        try:
            return self.tf_buffer.lookup_transform(self.world, self.base, when,
                                                   timeout=Duration(seconds=0.02))
        except Exception:  # noqa: BLE001
            return None

    def tick(self):
        ts = self.lookup(Time())
        if ts is None:
            return
        stamp = Time.from_msg(ts.header.stamp)
        t = stamp.nanoseconds / 1e9
        tr, q = ts.transform.translation, ts.transform.rotation
        rpy = quat_to_rpy(q.x, q.y, q.z, q.w)
        meas = np.array([tr.x, tr.y, tr.z, rpy[0], rpy[1], rpy[2]])

        if self.hist_t and t <= self.hist_t[-1]:
            return
        dt = 1.0 / self.rate
        if self.hist_t:
            dt = max(t - self.hist_t[-1], 1e-3)
        self.hist_t.append(t)
        for i in range(6):
            self.hist_v[i].append(meas[i])

        # --- 打点评估：先处理到点的预测 ---
        remaining = deque()
        for target_t, source_t, k, prediction in self.pending:
            if target_t > t:
                remaining.append((target_t, source_t, k, prediction))
            elif len(self.hist_t) >= 2 and self.hist_t[-2] <= target_t:
                t0 = self.hist_t[-2]
                fraction = (target_t-t0)/max(t-t0, 1e-9)
                actual = np.array([v[-2]+fraction*(v[-1]-v[-2]) for v in self.hist_v])
                e = np.linalg.norm(prediction[:3]-actual[:3])
                self.err_sum[k] += e*e
                self.err_cnt[k] += 1
        self.pending = remaining

        if self.method == "poly":
            pred = np.array([self.poly.predict(self.hist_t, self.hist_v[i], self.horizon)
                             for i in range(6)])
        else:
            for i in range(6):
                self.kfs[i].update(meas[i], dt)
            pred = np.array([self.kfs[i].predict(self.horizon) for i in range(6)])

        # 记录多 horizon 预测，等时间到点后评估
        preds = []
        tgt = t + self.horizon
        for k, h in enumerate(self.horizons):
            if self.method == "poly":
                p = np.array([self.poly.predict(self.hist_t, self.hist_v[i], h) for i in range(6)])
            else:
                p = np.array([self.kfs[i].predict(h) for i in range(6)])
            self.pending.append((t+h, t, k, p))


        # 发布主 horizon 的预测位姿
        out = PoseStamped()
        out.header.frame_id = self.world
        out.header.stamp = rclpy.time.Time(nanoseconds=int((t + self.horizon)*1e9)).to_msg()
        out.pose.position.x = float(pred[0])
        out.pose.position.y = float(pred[1])
        out.pose.position.z = float(pred[2])
        qx, qy, qz, qw = rpy_to_quat(pred[3], pred[4], pred[5])
        out.pose.orientation.x = qx
        out.pose.orientation.y = qy
        out.pose.orientation.z = qz
        out.pose.orientation.w = qw
        self.pub_pose.publish(out)

        now = self.get_clock().now()
        if (now - self.last_log).nanoseconds > 2_000_000_000:
            parts = []
            for k, h in enumerate(self.horizons):
                if self.err_cnt[k] > 0:
                    rms = math.sqrt(self.err_sum[k] / self.err_cnt[k]) * 1000
                    parts.append(f"{h*1000:.0f}ms:{rms:.2f}mm")
            self.get_logger().info("prediction RMS  " + "  ".join(parts))
            self.pub_err.publish(Float64MultiArray(data=[float(x) for x in self.err_sum]))
            self.last_log = now


def main():
    rclpy.init()
    node = Predictor()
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
