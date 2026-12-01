#!/usr/bin/env python3
"""Run in parallel with launch; save ground-truth endpoint position statistics."""
import argparse
import json
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--duration', type=float, default=40.)
    parser.add_argument('--warmup', type=float, default=15.)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    rclpy.init()
    node = Node('evaluate_compensation', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    errors, ages = [], []
    counts = [0]
    def error(msg):
        t = node.get_clock().now().nanoseconds*1e-9
        if t >= args.warmup:
            errors.append(msg.data[3])
    def state(msg):
        counts[0] += 1
        now = node.get_clock().now().nanoseconds*1e-9
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        ages.append(now-stamp)
    node.create_subscription(Float64MultiArray, '/compensation/error', error, 100)
    node.create_subscription(JointState, '/base/state', state, 100)
    deadline=time.monotonic()+args.duration
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.1)
    result={'samples':len(errors),'state_messages':counts[0]}
    if errors:
        result.update(position_rmse_mm=float(np.sqrt(np.mean(np.array(errors)**2))*1000),
                      position_peak_mm=float(max(errors)*1000))
    if ages:
        result['state_age_median_ms']=float(np.median(ages)*1000)
    Path(args.output).write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
    node.destroy_node()
    rclpy.try_shutdown()
    if not errors or not counts[0]:
        raise SystemExit('Missing compensation or estimator output')


if __name__=='__main__':
    main()
