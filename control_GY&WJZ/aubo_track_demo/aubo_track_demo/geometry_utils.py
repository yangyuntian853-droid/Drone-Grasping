# -*- coding: utf-8 -*-
"""向量 / 旋转小工具。

刻意不依赖 numpy、scipy、tf_transformations，避免环境缺包。
"""

import math


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def norm(a):
    return math.sqrt(dot(a, a))


def normalize(a):
    n = norm(a)
    if n < 1e-12:
        return (0.0, 0.0, 1.0)
    return scale(a, 1.0 / n)


def clamp_norm(v, vmax):
    """把向量长度限制在 vmax 以内（方向不变）。"""
    n = norm(v)
    if n > vmax and n > 1e-12:
        return scale(v, vmax / n)
    return v


def quat_from_matrix(r):
    """3x3 旋转矩阵 -> 四元数 (x, y, z, w)。"""
    tr = r[0][0] + r[1][1] + r[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2][1] - r[1][2]) / s
        y = (r[0][2] - r[2][0]) / s
        z = (r[1][0] - r[0][1]) / s
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0
        w = (r[2][1] - r[1][2]) / s
        x = 0.25 * s
        y = (r[0][1] + r[1][0]) / s
        z = (r[0][2] + r[2][0]) / s
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0
        w = (r[0][2] - r[2][0]) / s
        x = (r[0][1] + r[1][0]) / s
        y = 0.25 * s
        z = (r[1][2] + r[2][1]) / s
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0
        w = (r[1][0] - r[0][1]) / s
        x = (r[0][2] + r[2][0]) / s
        y = (r[1][2] + r[2][1]) / s
        z = 0.25 * s
    n = math.sqrt(x * x + y * y + z * z + w * w)
    return (x / n, y / n, z / n, w / n)


def tool_orientation(tool_z_dir):
    """构造一个姿态，使工具坐标系 z 轴指向 tool_z_dir。

    返回四元数 (x, y, z, w)。
    """
    z = normalize(tool_z_dir)
    ref = (0.0, 0.0, 1.0)
    if abs(dot(ref, z)) > 0.9:
        ref = (0.0, 1.0, 0.0)
    # y 轴：把参考方向投影到与 z 垂直的平面
    y = normalize(sub(ref, scale(z, dot(ref, z))))
    x = cross(y, z)
    m = [[x[0], y[0], z[0]],
         [x[1], y[1], z[1]],
         [x[2], y[2], z[2]]]
    return quat_from_matrix(m)
