// common.hpp —— 三个 C++ demo 共用的常量与小工具。
//
// 对应 Python 版 aubo_track_demo/geometry_utils.py 里的 tool_orientation()，
// 以及三个节点里重复出现的“等 future”“把秒转 Duration”等代码。
#ifndef AUBO_TRACK_DEMO_CPP__COMMON_HPP_
#define AUBO_TRACK_DEMO_CPP__COMMON_HPP_

#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/duration.hpp"
#include "geometry_msgs/msg/quaternion.hpp"

namespace aubo_demo
{

// 机械臂 6 个关节名，顺序与 URDF 链一致。
// 逆解返回的 joint_state 顺序不固定，取值时必须按名字查。
inline const std::vector<std::string> kJointNames = {
    "shoulder_joint", "upperArm_joint", "foreArm_joint",
    "wrist1_joint", "wrist2_joint", "wrist3_joint"};

// 新版官方速度限值；10 rad/s² 加速度仅为仿真设定，并非官方硬件最大值。
// 速度/仿真加速度（rad/s, rad/s^2），用于按关节能力算最短运动时间。
inline const std::array<double, 6> kVmax = {3.106686069, 3.106686069, 4.660029103, 4.136430327, 4.136430327, 4.136430327};
inline const std::array<double, 6> kAmax = {10.0, 10.0, 10.0, 10.0, 10.0, 10.0};

inline builtin_interfaces::msg::Duration makeDuration(double seconds)
{
  builtin_interfaces::msg::Duration d;
  d.sec = static_cast<int32_t>(seconds);
  d.nanosec = static_cast<uint32_t>((seconds - std::floor(seconds)) * 1e9);
  return d;
}

// 构造“工具 z 轴指向 zdir”的末端姿态四元数。
// 与 Python 版一致：以世界 z 为参考定滚转，使相机/吸盘朝向确定。
inline geometry_msgs::msg::Quaternion toolOrientation(double zx, double zy, double zz)
{
  double n = std::sqrt(zx * zx + zy * zy + zz * zz);
  if (n < 1e-9) { zx = 0.0; zy = 0.0; zz = 1.0; n = 1.0; }
  zx /= n; zy /= n; zz /= n;

  // ref 与 z 平行时换一个参考轴
  double rx = 0.0, ry = 0.0, rz = 1.0;
  if (std::fabs(rx * zx + ry * zy + rz * zz) > 0.99) { rx = 1.0; ry = 0.0; rz = 0.0; }

  // x = ref - (ref·z) z，归一化
  double d = rx * zx + ry * zy + rz * zz;
  double x0 = rx - d * zx, x1 = ry - d * zy, x2 = rz - d * zz;
  double xn = std::sqrt(x0 * x0 + x1 * x1 + x2 * x2);
  x0 /= xn; x1 /= xn; x2 /= xn;

  // y = z × x
  double y0 = zy * x2 - zz * x1;
  double y1 = zz * x0 - zx * x2;
  double y2 = zx * x1 - zy * x0;

  // 由旋转矩阵转四元数（列向量为 x,y,z）
  const double m00 = x0, m01 = y0, m02 = zx;
  const double m10 = x1, m11 = y1, m12 = zy;
  const double m20 = x2, m21 = y2, m22 = zz;
  const double tr = m00 + m11 + m22;
  geometry_msgs::msg::Quaternion q;
  if (tr > 0.0) {
    const double s = std::sqrt(tr + 1.0) * 2.0;
    q.w = 0.25 * s;
    q.x = (m21 - m12) / s;
    q.y = (m02 - m20) / s;
    q.z = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
    q.w = (m21 - m12) / s;
    q.x = 0.25 * s;
    q.y = (m01 + m10) / s;
    q.z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
    q.w = (m02 - m20) / s;
    q.x = (m01 + m10) / s;
    q.y = 0.25 * s;
    q.z = (m12 + m21) / s;
  } else {
    const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
    q.w = (m10 - m01) / s;
    q.x = (m02 + m20) / s;
    q.y = (m12 + m21) / s;
    q.z = 0.25 * s;
  }
  return q;
}

// 按关节能力算走完这段位移所需的最短时间（梯形速度曲线）。
inline double minDuration(const std::vector<double> & from, const std::vector<double> & to)
{
  double t_need = 0.0;
  for (size_t i = 0; i < kJointNames.size(); ++i) {
    const double d = std::fabs(to[i] - from[i]);
    if (d < 1e-6) { continue; }
    const double v = kVmax[i], a = kAmax[i];
    const double t_i = (d >= v * v / a) ? (d / v + v / a) : 2.0 * std::sqrt(d / a);
    t_need = std::max(t_need, t_i);
  }
  return std::max(t_need, 0.3);
}

// smoothstep：起止速度为零的插值系数，用于生成平滑关节斜坡。
inline double smoothstep(double s) { return s * s * (3.0 - 2.0 * s); }

}  // namespace aubo_demo

#endif  // AUBO_TRACK_DEMO_CPP__COMMON_HPP_
