#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""进程内运动学（PyKDL）—— 不走 /compute_ik 服务，IK 约 1ms。

为什么要这个：
    走 MoveIt 服务调用，一次往返约 190ms，控制环只能到 5Hz。
    40–50Hz 的视觉/控制要求进程内求解。

链从 URDF 直接构建（base_link → wrist3_Link），不依赖 kdl_parser_py。

自检：
    python3 -m aubo_track_demo.kdl_kinematics
    期望 q=0 时末端约 (0.0, -0.2945, 1.1305)（与 MoveIt /compute_fk 对齐）
"""

import math

import PyKDL

JOINTS = [
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
]

DEFAULT_URDF = "/home/aw/aubo_ws/install/aubo_description/share/aubo_description/urdf/aubo_i16_control.urdf"


def _parse_chain(urdf_path, base="base_link", tip="wrist3_Link"):
    """从 URDF 文本里抽出 base→tip 的关节序列。"""
    import xml.etree.ElementTree as ET

    root = ET.parse(urdf_path).getroot()
    joints = {}
    for j in root.findall("joint"):
        name = j.get("name")
        origin = j.find("origin")
        xyz = [0.0, 0.0, 0.0]
        rpy = [0.0, 0.0, 0.0]
        if origin is not None:
            if origin.get("xyz"):
                xyz = [float(v) for v in origin.get("xyz").split()]
            if origin.get("rpy"):
                rpy = [float(v) for v in origin.get("rpy").split()]
        axis = j.find("axis")
        ax = [0.0, 0.0, 1.0]
        if axis is not None and axis.get("xyz"):
            ax = [float(v) for v in axis.get("xyz").split()]
        joints[name] = {
            "type": j.get("type"),
            "parent": j.find("parent").get("link"),
            "child": j.find("child").get("link"),
            "xyz": xyz,
            "rpy": rpy,
            "axis": ax,
        }

    # base → tip 路径
    by_child = {v["child"]: k for k, v in joints.items()}
    chain_names = []
    link = tip
    while link != base:
        if link not in by_child:
            raise RuntimeError("找不到从 %s 到 %s 的链" % (base, tip))
        jname = by_child[link]
        chain_names.append(jname)
        link = joints[jname]["parent"]
    chain_names.reverse()
    return [joints[n] for n in chain_names]


def build_chain(urdf_path=DEFAULT_URDF, base="base_link", tip="wrist3_Link"):
    chain = PyKDL.Chain()
    for j in _parse_chain(urdf_path, base, tip):
        if j["type"] in ("revolute", "continuous"):
            # 注意：这里 q=0 时与 MoveIt 一致，但 q≠0 时会偏离——链构造尚未
            # 正确处理 URDF origin 的旋转次序，所以本模块目前**只用于 q=0 的
            # 粗校验**，实际末端测量请走 /compute_fk 或 Gazebo 位姿流。
            chain.addSegment(PyKDL.Segment(
                j["child"],
                PyKDL.Joint(PyKDL.Vector(0, 0, 0),
                            PyKDL.Vector(*j["axis"]), PyKDL.Joint.RotAxis),
                PyKDL.Frame(PyKDL.Rotation.RPY(*j["rpy"]),
                            PyKDL.Vector(*j["xyz"]))))
        elif j["type"] == "fixed":
            chain.addSegment(PyKDL.Segment(
                j["child"], PyKDL.Joint(PyKDL.Joint.Fixed),
                PyKDL.Frame(PyKDL.Rotation.RPY(*j["rpy"]),
                            PyKDL.Vector(*j["xyz"]))))
    return chain


class Kinematics:
    """正解 + 逆解（LMA），全部进程内。"""

    def __init__(self, urdf_path=DEFAULT_URDF, base="base_link", tip="wrist3_Link",
                 q_min=None, q_max=None):
        self.chain = build_chain(urdf_path, base, tip)
        self.fk = PyKDL.ChainFkSolverPos_recursive(self.chain)
        self.n = self.chain.getNrOfJoints()

        lo = list(q_min) if q_min is not None else [-6.2832] * self.n
        hi = list(q_max) if q_max is not None else [6.2832] * self.n
        self.q_min = PyKDL.JntArray(self.n)
        self.q_max = PyKDL.JntArray(self.n)
        for i in range(self.n):
            self.q_min[i] = lo[i]
            self.q_max[i] = hi[i]

        # IK 求解器惰性创建：只做正解（如末端测量）时完全不碰它。
        # 实测 NR_JL 在某些目标位姿上会让进程段错误，所以默认不构造。
        self._ik_nr = None
        self._ikv = None

    def _ensure_ik(self):
        if self._ik_nr is None:
            self._ikv = PyKDL.ChainIkSolverVel_pinv(self.chain)
            self._ik_nr = PyKDL.ChainIkSolverPos_NR_JL(
                self.chain, self.q_min, self.q_max, self.fk, self._ikv, 200, 1e-6)
        return self._ik_nr

    def fk_pose(self, q):
        qq = PyKDL.JntArray(self.n)
        for i in range(self.n):
            qq[i] = q[i]
        out = PyKDL.Frame()
        if self.fk.JntToCart(qq, out) < 0:
            return None
        return out

    def fk_xyz(self, q):
        f = self.fk_pose(q)
        if f is None:
            return None
        return (f.p.x(), f.p.y(), f.p.z())

    def ik_pose(self, frame, q_seed):
        qq = PyKDL.JntArray(self.n)
        for i in range(self.n):
            qq[i] = q_seed[i]
        out = PyKDL.JntArray(self.n)
        if self._ensure_ik().CartToJnt(qq, frame, out) >= 0:
            return [out[i] for i in range(self.n)]
        return None


def _rpy_frame(x, y, z, roll, pitch, yaw):
    return PyKDL.Frame(PyKDL.Rotation.RPY(roll, pitch, yaw), PyKDL.Vector(x, y, z))


def tool_frame(x, y, z, tool_z=(0.0, 0.0, -1.0)):
    """构造"工具 z 轴指向 tool_z"的末端位姿（位置固定为 x,y,z）。"""
    zdir = PyKDL.Vector(*tool_z)
    zdir.Normalize()
    ref = PyKDL.Vector(0, 1, 0) if abs(zdir.y()) < 0.9 else PyKDL.Vector(1, 0, 0)
    xdir = ref * zdir
    xdir.Normalize()
    ydir = zdir * xdir
    return PyKDL.Frame(PyKDL.Rotation(xdir, ydir, zdir), PyKDL.Vector(x, y, z))


if __name__ == "__main__":
    import time

    k = Kinematics()
    q0 = [0.0] * 6
    print("链长 =", k.chain.getNrOfJoints())
    print("q=0 的末端 xyz =", tuple(round(v, 4) for v in k.fk_xyz(q0)))
    print("  （MoveIt /compute_fk 在 q=0 时给出 (0.0, -0.2945, 1.1305)）")

    # 1) 自洽性：用 q0 的正解当目标，逆解应回到 q0
    r0 = k.fk_pose(q0)
    q_back = k.ik_pose(r0, [0.1] * 6)
    print("自洽测试 IK(fk(q0)) =",
          None if q_back is None else [round(v, 3) for v in q_back])

    # 2) 指定一个工具朝下的目标点
    target = tool_frame(0.45, 0.0, 0.50)
    q = k.ik_pose(target, q0)
    print("工具朝下 IK 解 =", None if q is None else [round(v, 3) for v in q])
    if q is not None:
        print("  回代 FK =", tuple(round(v, 4) for v in k.fk_xyz(q)))

    n = 200
    seed = q if q is not None else q0
    t0 = time.monotonic()
    ok = 0
    for _ in range(n):
        if k.ik_pose(target, seed) is not None:
            ok += 1
    print("IK %d 次成功 %d 次，平均 %.2f ms/次"
          % (n, ok, 1000 * (time.monotonic() - t0) / n))
