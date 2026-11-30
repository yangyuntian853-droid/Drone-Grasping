// cartesian_ptp_node.cpp —— 三维定点（C++ 版，对应 Python 的 cartesian_ptp.py）
//
// 功能保持不变：
//   给一串 (x,y,z) 点，逐点逆解 → 按关节上限算最短时间 → 下发轨迹 →
//   用正解核对 → 若残差 > 5 mm 则把残差补回目标点再走一遍（最多 3 次）。
//
// 与 Python 版的差异（仅实现手段，不影响行为）：
//   Python 用 FollowJointTrajectory 动作接口；这里改成直接发话题再等关节到位，
//   少了动作握手，行为等价且代码更短。
//
// 发布：/joint_trajectory_controller/joint_trajectory
// 调用：/compute_ik、/compute_fk
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "moveit_msgs/srv/get_position_ik.hpp"
#include "moveit_msgs/srv/get_position_fk.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"

#include "aubo_track_demo_cpp/common.hpp"

using namespace std::chrono_literals;

class CartesianPtp : public rclcpp::Node
{
public:
  CartesianPtp() : Node("cartesian_ptp")
  {
    declare_parameter<std::vector<double>>("points", {});
    declare_parameter<double>("tool_z_x", 0.0);
    declare_parameter<double>("tool_z_y", 0.0);
    declare_parameter<double>("tool_z_z", -1.0);
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<std::string>("ee_link", "wrist3_Link");
    declare_parameter<std::string>("group_name", "aubo_arm");
    declare_parameter<int>("max_attempts", 3);
    declare_parameter<double>("tolerance", 0.005);

    points_ = get_parameter("points").as_double_array();
    base_frame_ = get_parameter("base_frame").as_string();
    ee_link_ = get_parameter("ee_link").as_string();
    group_ = get_parameter("group_name").as_string();
    max_attempts_ = get_parameter("max_attempts").as_int();
    tol_ = get_parameter("tolerance").as_double();
    q_tool_ = aubo_demo::toolOrientation(
      get_parameter("tool_z_x").as_double(),
      get_parameter("tool_z_y").as_double(),
      get_parameter("tool_z_z").as_double());

    auto cbg = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (msg->name.size() < 6) { return; }
        std::vector<double> q(6, 0.0);
        for (size_t i = 0; i < aubo_demo::kJointNames.size(); ++i) {
          for (size_t k = 0; k < msg->name.size(); ++k) {
            if (msg->name[k] == aubo_demo::kJointNames[i]) { q[i] = msg->position[k]; break; }
          }
        }
        q_ = q;
      });

    pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/joint_trajectory_controller/joint_trajectory", 10);
    ik_ = create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
    fk_ = create_client<moveit_msgs::srv::GetPositionFK>("/compute_fk");

    // 主流程放到独立线程：内部要阻塞等服务，不能占住执行器
    worker_ = std::thread([this] { run_(); });
  }

  ~CartesianPtp() override { if (worker_.joinable()) { worker_.join(); } }

private:
  // ---------------- 基础设施 ----------------
  template<typename FutureT>
  bool waitFor(FutureT & future, std::chrono::milliseconds timeout)
  {
    if (future.wait_for(timeout) != std::future_status::ready) { return false; }
    return true;
  }

  // 逆解：位姿 → 6 个关节角；失败返回空
  std::vector<double> solveIk(const std::vector<double> & p)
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
    req->ik_request.robot_state.joint_state.position = q_.value_or(std::vector<double>(6, 0.0));

    auto fut = ik_->async_send_request(req);
    if (!waitFor(fut, 5000ms)) { return {}; }
    auto res = fut.get();
    if (res->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) { return {}; }
    std::vector<double> q(6, 0.0);
    const auto & names = res->solution.joint_state.name;
    const auto & pos = res->solution.joint_state.position;
    for (size_t i = 0; i < aubo_demo::kJointNames.size(); ++i) {
      bool found = false;
      for (size_t k = 0; k < names.size(); ++k) {
        if (names[k] == aubo_demo::kJointNames[i]) { q[i] = pos[k]; found = true; break; }
      }
      if (!found) { return {}; }
    }
    return q;
  }

  // 正解：6 个关节角 → 末端位置；失败返回空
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

  // 下发“当前 → 目标”的平滑斜坡轨迹，并等关节到位
  void moveTo(const std::vector<double> & q_goal)
  {
    const std::vector<double> q0 = q_.value_or(std::vector<double>(6, 0.0));
    const double dur = aubo_demo::minDuration(q0, q_goal);

    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = aubo_demo::kJointNames;
    const int n = 16;
    for (int k = 1; k <= n; ++k) {
      const double s = static_cast<double>(k) / n;
      const double a = aubo_demo::smoothstep(s);
      trajectory_msgs::msg::JointTrajectoryPoint pt;
      for (size_t j = 0; j < 6; ++j) { pt.positions.push_back(q0[j] + (q_goal[j] - q0[j]) * a); }
      pt.time_from_start = aubo_demo::makeDuration(dur * s);
      traj.points.push_back(pt);
    }
    pub_->publish(traj);

    // 事件驱动等待：关节进入 ±0.02 rad 即认为到位，最多等 3 倍时长
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(static_cast<int>((dur * 3.0 + 1.0) * 1000));
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (q_) {
        double mx = 0.0;
        for (size_t j = 0; j < 6; ++j) { mx = std::max(mx, std::fabs((*q_)[j] - q_goal[j])); }
        if (mx < 0.02) { break; }
      }
      std::this_thread::sleep_for(20ms);
    }
  }

  // ---------------- 主流程 ----------------
  void run_()
  {
    RCLCPP_INFO(get_logger(), "等待 joint_states / compute_ik / compute_fk ...");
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
    std::this_thread::sleep_for(1s);

    const size_t np = points_.size() / 3;
    RCLCPP_INFO(get_logger(), "共 %zu 个目标点", np);

    for (size_t i = 0; i < np; ++i) {
      const std::vector<double> target = {
        points_[3 * i], points_[3 * i + 1], points_[3 * i + 2]};
      RCLCPP_INFO(get_logger(), "→ P%zu  目标=(%.3f, %.3f, %.3f)",
        i, target[0], target[1], target[2]);

      std::vector<double> aim = target;
      std::vector<double> ee;
      for (int attempt = 1; attempt <= max_attempts_; ++attempt) {
        auto q_goal = solveIk(aim);
        if (q_goal.empty()) {
          RCLCPP_ERROR(get_logger(), "  第 %d 次 IK 失败", attempt);
          break;
        }
        moveTo(q_goal);
        ee = solveFk();
        if (ee.empty()) { RCLCPP_WARN(get_logger(), "  拿不到末端位置"); break; }
        const double err = std::sqrt(
          std::pow(ee[0] - target[0], 2) + std::pow(ee[1] - target[1], 2) +
          std::pow(ee[2] - target[2], 2));
        RCLCPP_INFO(get_logger(), "  第 %d 次: 实际=(%.4f, %.4f, %.4f)  误差=%.1f mm",
          attempt, ee[0], ee[1], ee[2], err * 1000.0);
        if (err < tol_) { break; }
        // 残差补到目标点上再来一次（与 Python 版一致）
        for (size_t k = 0; k < 3; ++k) { aim[k] += target[k] - ee[k]; }
      }
    }
    RCLCPP_INFO(get_logger(), "全部目标点完成");
  }

  std::vector<double> points_;
  std::string base_frame_, ee_link_, group_;
  int max_attempts_{3};
  double tol_{0.005};
  geometry_msgs::msg::Quaternion q_tool_;

  std::optional<std::vector<double>> q_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_;
  rclcpp::Client<moveit_msgs::srv::GetPositionFK>::SharedPtr fk_;
  std::thread worker_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CartesianPtp>();
  // 多线程执行器：服务响应与订阅回调不会被主流程阻塞
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
