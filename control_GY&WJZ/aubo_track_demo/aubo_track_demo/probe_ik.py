#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线探针：对若干候选位姿调 /compute_ik，再用 /compute_fk 回代，看是否真能到。

用来判断"朝向 + 距离"这个组合是否物理可行，不参与任何 demo 控制。
"""
import time

import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionFK, GetPositionIK

from aubo_track_demo.geometry_utils import tool_orientation

JOINTS = ["shoulder_joint", "upperArm_joint", "foreArm_joint",
          "wrist1_joint", "wrist2_joint", "wrist3_joint"]

CANDIDATES = [
    ("80% 臂展 + 工具朝 +y", (0.59, -0.05, 0.50), (0.0, 1.0, 0.0)),
    ("80% 臂展 + 工具朝 −y", (0.59, 0.05, 0.50), (0.0, -1.0, 0.0)),
    ("70% 臂展 + 工具朝 +y", (0.46, -0.05, 0.50), (0.0, 1.0, 0.0)),
    ("60% 臂展 + 工具朝 +y", (0.36, -0.05, 0.50), (0.0, 1.0, 0.0)),
    ("80% 臂展 + 工具朝下", (0.59, 0.0, 0.50), (0.0, 0.0, -1.0)),
]


class Probe(Node):
    def __init__(self):
        super().__init__("probe_ik")
        self.ik = self.create_client(GetPositionIK, "/compute_ik")
        self.fk = self.create_client(GetPositionFK, "/compute_fk")
        ok1 = self.ik.wait_for_service(timeout_sec=60.0)
        ok2 = self.fk.wait_for_service(timeout_sec=60.0)
        print("服务就绪：compute_ik=%s compute_fk=%s" % (ok1, ok2))

    def _wait(self, fut, timeout=10.0):
        # 关键：必须 spin，否则 future 永远不会完成（初版就是漏了这句）
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result() if fut.done() else None

    def run_one(self, name, pos, tool):
        q_tool = tool_orientation(tool)
        req = GetPositionIK.Request()
        ir = req.ik_request
        ir.group_name = "aubo_arm"
        ir.ik_link_name = "wrist3_Link"
        ir.pose_stamped.header.frame_id = "base_link"
        ir.pose_stamped.pose.position.x, ir.pose_stamped.pose.position.y, \
            ir.pose_stamped.pose.position.z = pos
        (ir.pose_stamped.pose.orientation.x, ir.pose_stamped.pose.orientation.y,
         ir.pose_stamped.pose.orientation.z,
         ir.pose_stamped.pose.orientation.w) = q_tool
        ir.avoid_collisions = False
        ir.robot_state.joint_state.name = list(JOINTS)
        ir.robot_state.joint_state.position = [0.0] * 6
        res = self._wait(self.ik.call_async(req))
        if res is None or res.error_code.val != 1:
            print("  %-24s IK 失败 (code=%s)" % (name, None if res is None else res.error_code.val))
            return
        names = list(res.solution.joint_state.name)
        vals = list(res.solution.joint_state.position)
        q = [float(vals[names.index(j)]) for j in JOINTS]

        fr = GetPositionFK.Request()
        fr.header.frame_id = "base_link"
        fr.fk_link_names = ["wrist3_Link"]
        fr.robot_state.joint_state.name = list(JOINTS)
        fr.robot_state.joint_state.position = q
        r2 = self._wait(self.fk.call_async(fr))
        if r2 is None or not r2.pose_stamped:
            print("  %-24s FK 失败" % name)
            return
        p = r2.pose_stamped[0].pose.position
        err = ((p.x - pos[0]) ** 2 + (p.y - pos[1]) ** 2 + (p.z - pos[2]) ** 2) ** 0.5
        print("  %-24s 回代误差 = %.1f mm   q=%s"
              % (name, err * 1000, [round(v, 2) for v in q]))


def main():
    rclpy.init()
    node = Probe()
    print("位姿可达性检查（种子均为 q=0）：")
    for name, pos, tool in CANDIDATES:
        node.run_one(name, pos, tool)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
