#!/usr/bin/env python3
"""Raw Gazebo IMU + explicitly simulated external height aiding.

Input delay applies to BOTH sensors, preserving acquisition timestamps.
Only the height sensor simulator reads platform truth. No attitude truth is used.
"""
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from geometry_msgs.msg import PointStamped
from motion_models import PlatformFilter


class Estimator(Node):
    def __init__(self):
        super().__init__('base_state_estimator')
        for name, value in [('sensor_delay_ms', 0.), ('height_std', .002),
                            ('height_rate', 20.), ('seed', 7)]:
            self.declare_parameter(name, value)
        self.delay = self.get_parameter('sensor_delay_ms').value/1000.
        self.std = self.get_parameter('height_std').value
        self.period = 1./self.get_parameter('height_rate').value
        self.rng = np.random.default_rng(self.get_parameter('seed').value)
        self.filter = PlatformFilter(self.std)
        self.queue = deque()
        self.last_imu = None
        self.last_height = -float('inf')
        self.height_ready = False
        self.pub = self.create_publisher(JointState, '/base/state', 10)
        self.height_pub = self.create_publisher(PointStamped, '/base/height', 10)
        self.create_subscription(Imu, '/base/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_truth, 50)
        self.create_timer(.005, self.flush)

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def enqueue(self, kind, stamp, data):
        t = stamp.sec + stamp.nanosec*1e-9
        self.queue.append((self.now()+self.delay, kind, t, stamp, data))

    def on_imu(self, msg):
        g, a = msg.angular_velocity, msg.linear_acceleration
        self.enqueue('imu', msg.header.stamp, ([g.x,g.y,g.z], [a.x,a.y,a.z]))

    def on_truth(self, msg):
        t = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if t-self.last_height < self.period or 'platform_z_joint' not in msg.name:
            return
        self.last_height = t
        z = msg.position[msg.name.index('platform_z_joint')]+self.rng.normal(0., self.std)
        self.enqueue('height', msg.header.stamp, z)

    def flush(self):
        now = self.now()
        while self.queue and self.queue[0][0] <= now:
            _, kind, t, stamp, data = self.queue.popleft()
            if kind == 'height':
                self.filter.height(data)
                self.height_ready = True
                out = PointStamped()
                out.header.stamp, out.header.frame_id = stamp, 'platform_base'
                out.point.z = float(data)
                self.height_pub.publish(out)
                continue
            dt = .005 if self.last_imu is None else t-self.last_imu
            if dt <= 0 or dt > .25:
                self.last_imu = t
                continue
            self.last_imu = t
            state = self.filter.imu(*data, dt)
            if not self.height_ready:
                continue
            out = JointState()
            out.header.stamp, out.header.frame_id = stamp, 'platform_base'
            out.name = ['platform_z_joint', 'platform_roll_joint', 'platform_pitch_joint']
            out.position = state.tolist()
            self.pub.publish(out)


def main():
    rclpy.init()
    node = Estimator()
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


if __name__ == '__main__':
    main()
