#!/usr/bin/env python3
"""摇摆平台（“小船”）控制：持续给 platform_controller 发布正弦叠加的位置指令。

平台由 3 个真实关节组成（在 URDF 里）：
    platform_z_joint      prismatic  Z  -> 上下起伏 heave
    platform_roll_joint   revolute   X  -> 横摇 roll
    platform_pitch_joint  revolute   Y  -> 纵摇 pitch

运动是“多频正弦叠加”，比单一正弦更像真实海面：
    s(t) = sum_k  a_k * sin(2*pi*t/T_k + phi_k)
其中 T_k = T, T/1.73, T/2.91，a_k = 1.0, 0.45, 0.22（归一化到峰值 ≈ 1）。

因为是通过关节伺服驱动，位置/速度连续，物理引擎不会抖。
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class WaveBase(Node):
    def __init__(self):
        super().__init__('wave_base')

        self.declare_parameter('heave', 0.05)        # 起伏幅度 (m)
        self.declare_parameter('roll', 0.03)         # 横摇幅度 (rad)
        self.declare_parameter('pitch', 0.02)        # 纵摇幅度 (rad)
        self.declare_parameter('period', 6.0)        # 主周期 (s)
        self.declare_parameter('rate', 100.0)        # 指令发布频率 (Hz)
        self.declare_parameter('topic', '/platform_controller/commands')
        self.declare_parameter('wave_mode', 'irregular')
        self.declare_parameter('seed', 7)
        self.declare_parameter('ramp_sec', 0.0)
        self.declare_parameter('wait_for_compensator', False)

        self.heave = float(self.get_parameter('heave').value)
        self.roll_amp = float(self.get_parameter('roll').value)
        self.pitch_amp = float(self.get_parameter('pitch').value)
        self.period = max(float(self.get_parameter('period').value), 0.5)
        self.rate = max(float(self.get_parameter('rate').value), 10.0)
        self.mode = self.get_parameter('wave_mode').value
        if self.mode not in ('irregular', 'multisine'):
            raise ValueError('wave_mode must be irregular or multisine')
        self.ramp = max(0., self.get_parameter('ramp_sec').value)
        self.started = None
        self.ready = not self.get_parameter('wait_for_compensator').value
        qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool,'/compensation/ready',self.on_ready,qos)
        rng = np.random.default_rng(self.get_parameter('seed').value)
        # Dimensionless Pierson-Moskowitz shaped spectrum around the peak.
        self.freq = np.linspace(.45, 3.5, 32)
        spectrum = self.freq**-5*np.exp(-1.25*self.freq**-4)
        self.weights = np.sqrt(spectrum)
        self.weights /= self.weights.sum()
        self.phases = rng.uniform(0., 2.*math.pi, 32)
        topic = self.get_parameter('topic').value

        # 三个分量的周期比与幅值比（主浪 + 两个次级浪）
        self.ratios = [(1.0, 1.0), (1.73, 0.45), (2.91, 0.22)]
        self.norm = sum(a for _, a in self.ratios)

        # 每个轴不同的相位，避免三个轴完全同步
        self.phase_z = [0.0, 1.1, 2.3]
        self.phase_roll = [0.5, 2.0, 4.1]
        self.phase_pitch = [1.6, 3.4, 0.7]

        self.pub = self.create_publisher(Float64MultiArray, topic, 10)
        self.create_timer(1.0 / self.rate, self.tick)

        self.get_logger().info(
            f'wave_base(joint-driven): heave={self.heave}m roll={self.roll_amp}rad '
            f'pitch={self.pitch_amp}rad period={self.period}s rate={self.rate}Hz -> {topic}')

    def _sea(self, t, phases):
        if self.mode == 'irregular':
            # Shared sea realization, axis response phase and frequency shaping.
            phase = phases[0]
            return float(np.sum(self.weights*np.sin(2*math.pi/self.period*self.freq*t+self.phases+phase)))
        """多频叠加，返回 [-1, 1] 附近的归一化值。"""
        w = 2.0 * math.pi / self.period
        s = 0.0
        for (r, a), phi in zip(self.ratios, phases):
            s += a * math.sin(w * r * t + phi)
        return s / self.norm

    def on_ready(self, msg):
        if msg.data:
            self.ready = True

    def tick(self):
        if not self.ready:
            self.pub.publish(Float64MultiArray(data=[0.,0.,0.]))
            return
        now = self.get_clock().now().nanoseconds*1e-9
        if self.started is None:
            self.started = now
        t = now-self.started
        fraction = 1. if self.ramp == 0 else min(1.,max(0.,t/self.ramp))
        ramp = fraction**3*(10.-15.*fraction+6.*fraction**2)
        z = self.heave * self._sea(t, self.phase_z)
        roll = self.roll_amp * self._sea(t, self.phase_roll)
        pitch = self.pitch_amp * self._sea(t, self.phase_pitch)

        # 限幅，和 URDF 里的 joint limit 对齐
        z = max(-0.5, min(0.5, z))
        roll = max(-0.7, min(0.7, roll))
        pitch = max(-0.7, min(0.7, pitch))

        msg = Float64MultiArray()
        msg.data = [ramp*z, ramp*roll, ramp*pitch]
        self.pub.publish(msg)



def main():
    rclpy.init()
    node = WaveBase()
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
