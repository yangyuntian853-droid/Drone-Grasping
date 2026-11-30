// pendulum_track_node.cpp —— 摆动目标表面跟随（C++ 版，对应 Python 的 pendulum_servo.py）
//
// 功能保持不变：
//   1) 启动时按"预设的摆动模型"预解 60 个路点（只在这一步用逆解服务）
//   2) 先回初始位形，再以 30 Hz 逐周期查表插值下发（带 8 点前瞻）
//   3) 每 60 周期用正解量一次末端，与目标点比，统计跟踪误差
//   4) 结束后回初始位形
//
// 与 Python 版的差异：Python 用独立线程 + 定时器；这里直接用 ROS 墙上定时器，
// 回调里不调用阻塞服务（正解每 60 周期才调一次，可接受）。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "moveit_msgs/srv/get_position_ik.hpp"
#include "moveit_msgs/srv/get_position_fk.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"

#include "aubo_track_demo_cpp/common.hpp"

using namespace std::chrono_literals;

class PendulumTrack : public rclcpp::Node
{
public:
  PendulumTrack() : Node("pendulum_servo")
  {
    // ---- 摆动模型参数（只用于预解，不参与运行时控制）----
    declare_parameter<std::vector<double>>("pivot", {0.59, 0.0, 1.15});
    declare_parameter<double>("length", 0.65);
    declare_parameter<double>("amp_deg", 5.0);
    declare_parameter<int>("waypoints", 60);
    declare_parameter<double>("lead", 0.10);
    declare_parameter<int>("lookahead", 8);
    declare_parameter<double>("control_rate", 30.0);
    declare_parameter<double>("duration", 15.0);

    // ---- 工具与坐标系 ----
    declare_parameter<double>("tool_z_x", 0.0);
    declare_parameter<double>("tool_z_y", -1.0);
    declare_parameter<double>("tool_z_z", 0.0);
    declare_parameter<double>("face_half", 0.03);
    declare_parameter<double>("standoff", 0.02);
    declare_parameter<std::vector<double>>("approach_dir", {-0.0, 1.0, 0.0});
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<std::string>("ee_link", "wrist3_Link");
    declare_parameter<std::string>("group_name", "aubo_arm");

    // ---- 复位 ----
    declare_parameter<std::vector<double>>("home_pose", std::vector<double>(6, 0.0));
    declare_parameter<bool>("return_home", true);

    pivot_ = get_parameter("pivot").as_double_array();
    length_ = get_parameter("length").as_double();
    amp_ = get_parameter("amp_deg").as_double() * M_PI / 180.0;
    waypoints_ = get_parameter("waypoints").as_int();
    lead_ = get_parameter("lead").as_double();
    lookahead_ = get_parameter("lookahead").as_int();
    rate_ = get_parameter("control_rate").as_double();
    duration_ = get_parameter("duration").as_double();

    base_frame_ = get_parameter("base_frame").as_string();
    ee_link_ = get_parameter("ee_link").as_string();
    group_ = get_parameter("group_name").as_string();
    face_half_ = get_parameter("face_half").as_double();
    standoff_ = get_parameter("standoff").as_double();
    approach_ = get_parameter("approach_dir").as_double_array();
    q_tool_ = aubo_demo::toolOrientation(
      get_parameter("tool_z_x").as_double(),
      get_parameter("tool_z_y").as_double(),
      get_parameter("tool_z_z").as_double());
    home_ = get_parameter("home_pose").as_double_array();
    return_home_ = get_parameter("return_home").as_bool();

    period_ = 2.0 * M_PI * std::sqrt(length_ / 9.81);

    sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) { onJoints(msg); });
    pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/joint_trajectory_controller/joint_trajectory", 10);
    ik_ = create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
    fk_ = create_client<moveit_msgs::srv::GetPositionFK>("/compute_fk");

    // 启动流程放独立线程（要阻塞等依赖与预解）
    worker_ = std::thread([this] { bootstrap_(); });
  }

  ~PendulumTrack() override { if (worker_.joinable()) { worker_.join(); } }

private:
  void onJoints(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::vector<double> q(6, 0.0);
    for (size_t i = 0; i < aubo_demo::kJointNames.size(); ++i) {
      bool found = false;
      for (size_t k = 0; k < msg->name.size(); ++k) {
        if (msg->name[k] == aubo_demo::kJointNames[i]) { q[i] = msg->position[k]; found = true; break; }
      }
      if (!found) { return; }
    }
    q_ = q;
  }

  template<typename FutureT>
  bool waitFor(FutureT & fut, std::chrono::milliseconds t)
  { return fut.wait_for(t) == std::future_status::ready; }

  // 目标点（含表面偏移）在时刻 t 的位置
  std::vector<double> targetAt(double t) const
  {
    const double theta = amp_ * std::sin(2.0 * M_PI * t / period_);
    const double bx = pivot_[0] + length_ * std::sin(theta);
    const double by = pivot_[1];
    const double bz = pivot_[2] - length_ * std::cos(theta);
    const double off = face_half_ + standoff_;
    return {bx + approach_[0] * off, by + approach_[1] * off, bz + approach_[2] * off};
  }

  std::vector<double> solveIk(const std::vector<double> & p, const std::vector<double> & seed)
  {
    auto req = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
    req->ik_request.group_name = group_;
    req->ik_request.ik_link_name = ee_link_;
    req->ik_request.pose_stamped.header.frame_id = base_frame_;
    req->ik_request.pose_stamped.header.stamp = now();
    req->ik_request.pose_stamped.pose.position.x = p[0];
    req->ik_request.pose_stamped.pose.position.y = p[1];
    req->ik_request.pose_stamped.pose.position.z = p[2];
    req->ik_request.pose_stamped.pose.orientation = q_tool_;
    req->ik_request.avoid_collisions = false;
    req->ik_request.robot_state.joint_state.name = aubo_demo::kJointNames;
    req->ik_request.robot_state.joint_state.position = seed;

    auto fut = ik_->async_send_request(req);
    if (!waitFor(fut, 5000ms)) { return {}; }
    auto res = fut.get();
    if (res->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) { return {}; }
    std::vector<double> q(6, 0.0);
    for (size_t i = 0; i < aubo_demo::kJointNames.size(); ++i) {
      bool found = false;
      for (size_t k = 0; k < res->solution.joint_state.name.size(); ++k) {
        if (res->solution.joint_state.name[k] == aubo_demo::kJointNames[i]) {
          q[i] = res->solution.joint_state.position[k]; found = true; break;
        }
      }
      if (!found) { return {}; }
    }
    return q;
  }

  std::vector<double> solveFk()
  {
    if (!q_) { return {}; }
    auto req = std::make_shared<moveit_msgs::srv::GetPositionFK::Request>();
    req->header.frame_id = base_frame_;
    req->fk_link_names = {ee_link_};
    req->robot_state.joint_state.name = aubo_demo::kJointNames;
    req->robot_state.joint_state.position = *q_;
    auto fut = fk_->async_send_request(req);
    if (!waitFor(fut, 3000ms)) { return {}; }
    auto res = fut.get();
    if (res->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
        res->pose_stamped.empty()) { return {}; }
    const auto & p = res->pose_stamped[0].pose.position;
    return {p.x, p.y, p.z};
  }

  // 复位：平滑斜坡 + 等到位
  void gotoPose(const std::vector<double> & goal, const std::string & label)
  {
    const std::vector<double> q0 = q_.value_or(std::vector<double>(6, 0.0));
    const double dur = std::max(aubo_demo::minDuration(q0, goal), 0.4);
    RCLCPP_INFO(get_logger(), "  [复位] %s（%.1f s）", label.c_str(), dur);

    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = aubo_demo::kJointNames;
    const int n = 8;
    for (int k = 1; k <= n; ++k) {
      const double s = static_cast<double>(k) / n;
      const double a = aubo_demo::smoothstep(s);
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      for (size_t j = 0; j < 6; ++j) { pt.positions.push_back(q0[j] + (goal[j] - q0[j]) * a); }
      pt.time_from_start = aubo_demo::makeDuration(dur * s);
      traj.points.push_back(pt);
    }
    pub_->publish(traj);

    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(static_cast<int>((dur * 3.0 + 1.0) * 1000));
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (q_) {
        double mx = 0.0;
        for (size_t j = 0; j < 6; ++j) { mx = std::max(mx, std::fabs((*q_)[j] - goal[j])); }
        if (mx < 0.02) { break; }
      }
      std::this_thread::sleep_for(20ms);
    }
  }

  // 预解：把一圈摆动离散成 waypoints 个路点，逐点逆解（顺序播种）
  bool precompute()
  {
    RCLCPP_INFO(get_logger(), "预解 %d 个路点（周期 %.2f s）...", waypoints_, period_);
    std::vector<double> seed = q_.value_or(std::vector<double>(6, 0.0));
    table_.clear();
    const auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < waypoints_; ++k) {
      const double tk = period_ * static_cast<double>(k) / waypoints_;
      auto sol = solveIk(targetAt(tk), seed);
      if (sol.empty()) {
        RCLCPP_ERROR(get_logger(), "第 %d 个路点 IK 失败", k);
        return false;
      }
      seed = sol;
      table_.push_back(sol);
    }
    const double dt = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - t0).count();
    RCLCPP_INFO(get_logger(), "预解完成，用时 %.1f s", dt);
    return true;
  }

  // 按时间在预解表上线性插值
  std::vector<double> interp(double t) const
  {
    const int n = static_cast<int>(table_.size());
    double phase = std::fmod(t, period_) / period_ * n;
    if (phase < 0) { phase += n; }
    const int i0 = static_cast<int>(std::floor(phase)) % n;
    const int i1 = (i0 + 1) % n;
    const double f = phase - std::floor(phase);
    std::vector<double> q(6);
    for (size_t j = 0; j < 6; ++j) {
      q[j] = table_[i0][j] * (1.0 - f) + table_[i1][j] * f;
    }
    return q;
  }

  // ---------------- 启动 ----------------
  void bootstrap_()
  {
    RCLCPP_INFO(get_logger(), "等待 joint_states / compute_ik ...");
    ik_->wait_for_service(30s);
    fk_->wait_for_service(30s);
    const auto t0 = std::chrono::steady_clock::now();
    while (rclcpp::ok() && !q_) {
      if (std::chrono::steady_clock::now() - t0 > 60s) {
        RCLCPP_ERROR(get_logger(), "拿不到 /joint_states，退出");
        return;
      }
      std::this_thread::sleep_for(200ms);
    }

    // 开始前先回初始位形（避免从出生姿态直接扑向目标）
    if (return_home_) { gotoPose(home_, "回到初始位形"); }
    if (!precompute()) { return; }

    RCLCPP_INFO(get_logger(),
      "单摆跟踪：摆长 %.2f m 摆幅 %.1f° 周期 %.2f s 控制环 %.0f Hz",
      length_, amp_ * 180.0 / M_PI, period_, rate_);

    started_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_), [this] { tick_(); });
  }

  // ---------------- 每周期 ----------------
  void tick_()
  {
    if (table_.empty()) { return; }
    const double t = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started_).count();
    if (t > duration_) {
      timer_->cancel();
      if (return_home_) { gotoPose(home_, "回到初始位形"); }
      report_();
      return;
    }

    // 前瞻下发：一次发 lookahead 个点，避免单点轨迹被下一条抢占
    const double dt = 1.0 / rate_;
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = aubo_demo::kJointNames;
    for (int k = 1; k <= lookahead_; ++k) {
      auto q = interp(t + lead_ + k * dt);
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      pt.positions = q;
      pt.time_from_start = aubo_demo::makeDuration(k * dt);
      traj.points.push_back(pt);
    }
    pub_->publish(traj);
    ++sent_;

    // 每 60 周期量一次误差（正解要调服务，不宜过密）
    if (sent_ % 60 == 0) {
      auto ee = solveFk();
      if (!ee.empty()) {
        auto tgt = targetAt(t);
        const double e = std::sqrt(
          std::pow(ee[0] - tgt[0], 2) + std::pow(ee[1] - tgt[1], 2) +
          std::pow(ee[2] - tgt[2], 2));
        errors_.push_back({t, e});
        RCLCPP_INFO(get_logger(), "  t=%.1f s  末端=(%.3f,%.3f,%.3f)  目标=(%.3f,%.3f,%.3f)  误差=%.1f mm",
          t, ee[0], ee[1], ee[2], tgt[0], tgt[1], tgt[2], e * 1000.0);
      }
    }
  }

  void report_()
  {
    if (errors_.empty()) {
      RCLCPP_WARN(get_logger(), "结束：没有采到误差");
      return;
    }
    double sum = 0.0, mx = 0.0, ss = 0.0;
    int nss = 0;
    for (const auto & e : errors_) {
      sum += e.second; mx = std::max(mx, e.second);
      if (e.first > 4.0) { ss += e.second; ++nss; }
    }
    const double total = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started_).count();
    RCLCPP_INFO(get_logger(),
      "结束：%d 周期（平均 %.1f Hz），误差均值 %.1f mm，稳态均值 %.1f mm / 最大 %.1f mm",
      sent_, sent_ / total, sum / errors_.size() * 1000.0,
      (nss ? ss / nss : 0.0) * 1000.0, mx * 1000.0);
  }

  // ---- 参数 ----
  std::vector<double> pivot_, approach_, home_;
  double length_{0.65}, amp_{0.087}, lead_{0.1}, rate_{30.0}, duration_{15.0};
  double face_half_{0.03}, standoff_{0.02}, period_{1.62};
  int waypoints_{60}, lookahead_{8};
  bool return_home_{true};
  std::string base_frame_, ee_link_, group_;
  geometry_msgs::msg::Quaternion q_tool_;

  // ---- 状态 ----
  std::optional<std::vector<double>> q_;
  std::vector<std::vector<double>> table_;
  std::vector<std::pair<double, double>> errors_;
  std::chrono::steady_clock::time_point started_;
  int sent_{0};

  // ---- ROS ----
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_;
  rclcpp::Client<moveit_msgs::srv::GetPositionFK>::SharedPtr fk_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread worker_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PendulumTrack>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
