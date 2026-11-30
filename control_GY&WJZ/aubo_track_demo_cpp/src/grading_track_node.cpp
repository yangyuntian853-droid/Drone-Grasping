// grading_track_node.cpp —— 粗精分级跟踪（C++ 版，对应 Python 的 grading_track.py）
//
// 功能保持不变（专利实施例三的三段状态机）：
//   粗跟踪 APPROACH -- d ≤ r 且 2σ ≤ Δ1 --> 精跟踪 FOLLOW
//   精跟踪 FOLLOW   -- d ≥ R 或 2σ > Δ2  --> 粗跟踪 APPROACH
//   精跟踪 FOLLOW   -- d ≤ r0            --> 伸出 EXTEND
//   伸出 EXTEND     -- d ≥ 2·r0 或超时    --> 精跟踪 FOLLOW
//   r < d < R 保持原模式（滞回带）；R 由目标速度自适应 = r + 2·v_t·(t_lat+t_servo) + m
//
// ★ 位置来源只有 /vision/target，不使用摆长/摆幅/相位。
// ★ 每周期写一行 CSV（t, state, d, 2σ, R, ee, pred），供专利图 6。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "moveit_msgs/srv/get_position_ik.hpp"
#include "moveit_msgs/srv/get_position_fk.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"

#include "aubo_track_demo_cpp/common.hpp"

using namespace std::chrono_literals;

class GradingTrack : public rclcpp::Node
{
public:
  GradingTrack() : Node("grading_track")
  {
    // ---- 阈值（专利 S3）----
    declare_parameter<double>("r", 0.060);
    declare_parameter<double>("R", 0.110);
    declare_parameter<double>("r0", 0.030);
    declare_parameter<double>("delta1", 0.0175);
    declare_parameter<double>("delta2", 0.035);
    // ---- 自适应缓冲带 ----
    declare_parameter<bool>("auto_buffer", true);
    declare_parameter<double>("t_lat", 0.10);
    declare_parameter<double>("t_servo", 0.10);
    declare_parameter<double>("buffer_min", 0.05);
    declare_parameter<double>("buffer_max", 0.25);
    declare_parameter<double>("buffer_m", 0.02);
    // ---- 迁移确认与伸出段 ----
    declare_parameter<int>("n_confirm", 2);
    declare_parameter<double>("extend_timeout", 0.8);
    // ---- 几何与工具 ----
    declare_parameter<double>("face_half", 0.04);
    declare_parameter<double>("standoff", 0.0);
    declare_parameter<std::vector<double>>("approach_dir", {-1.0, 0.0, 0.0});
    declare_parameter<double>("tool_z_x", 0.0);
    declare_parameter<double>("tool_z_y", 0.0);
    declare_parameter<double>("tool_z_z", -1.0);
    // ---- 控制 ----
    declare_parameter<double>("control_rate", 30.0);
    declare_parameter<double>("approach_rate", 15.0);
    declare_parameter<int>("fk_every", 3);
    declare_parameter<double>("duration", 18.0);
    declare_parameter<std::string>("csv_path", "/tmp/grading_track.csv");
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<std::string>("ee_link", "wrist3_Link");
    declare_parameter<std::string>("group_name", "aubo_arm");

    r_ = get_parameter("r").as_double();
    R_ = get_parameter("R").as_double();
    r0_ = get_parameter("r0").as_double();
    delta1_ = get_parameter("delta1").as_double();
    delta2_ = get_parameter("delta2").as_double();
    auto_buffer_ = get_parameter("auto_buffer").as_bool();
    t_lat_ = get_parameter("t_lat").as_double();
    t_servo_ = get_parameter("t_servo").as_double();
    buffer_min_ = get_parameter("buffer_min").as_double();
    buffer_max_ = get_parameter("buffer_max").as_double();
    buffer_m_ = get_parameter("buffer_m").as_double();
    n_confirm_ = get_parameter("n_confirm").as_int();
    extend_timeout_ = get_parameter("extend_timeout").as_double();
    face_half_ = get_parameter("face_half").as_double();
    standoff_ = get_parameter("standoff").as_double();
    approach_ = get_parameter("approach_dir").as_double_array();
    q_tool_ = aubo_demo::toolOrientation(
      get_parameter("tool_z_x").as_double(),
      get_parameter("tool_z_y").as_double(),
      get_parameter("tool_z_z").as_double());
    rate_ = get_parameter("control_rate").as_double();
    approach_rate_ = get_parameter("approach_rate").as_double();
    fk_every_ = std::max(1, static_cast<int>(get_parameter("fk_every").as_int()));
    duration_ = get_parameter("duration").as_double();
    csv_path_ = get_parameter("csv_path").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    ee_link_ = get_parameter("ee_link").as_string();
    group_ = get_parameter("group_name").as_string();

    sub_js_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr m) { onJoints(m); });
    sub_vis_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/vision/target", 10,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) { onVision(m); });
    pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/joint_trajectory_controller/joint_trajectory", 10);
    ik_ = create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
    fk_ = create_client<moveit_msgs::srv::GetPositionFK>("/compute_fk");

    worker_ = std::thread([this] { bootstrap_(); });
  }

  ~GradingTrack() override { if (worker_.joinable()) { worker_.join(); } }

private:
  enum class State { Approach, Follow, Extend };
  static const char * name(State s)
  {
    switch (s) {
      case State::Approach: return "APPROACH";
      case State::Follow: return "FOLLOW";
      default: return "EXTEND";
    }
  }

  // ---------------- 回调 ----------------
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

  void onVision(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    // 时间基准用采集时刻（header.stamp），延迟补偿靠它
    const double cap = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    const auto & p = msg->pose.pose.position;
    if (est_) {
      const auto & prev = *est_;
      const double dt = std::max(cap - prev.cap, 1e-3);
      const double raw[3] = {(p.x - prev.p[0]) / dt, (p.y - prev.p[1]) / dt, (p.z - prev.p[2]) / dt};
      const double a = 0.9;   // 低通：抑制差分噪声
      for (int i = 0; i < 3; ++i) { vel_[i] = a * vel_[i] + (1.0 - a) * raw[i]; }
      ++vel_count_;
    }
    Est e; e.cap = cap; e.p = {p.x, p.y, p.z};
    est_ = e;
    if (sigma_ <= 0.0) { sigma_ = std::sqrt(std::max(msg->pose.covariance[0], 1e-8)); }
  }

  // ---------------- 工具 ----------------
  std::vector<double> predict(double horizon) const
  {
    if (!est_) { return {}; }
    const double now_s = this->now().seconds();
    const double lag = std::max(now_s - est_->cap, 0.0) + horizon;
    const double v[3] = {vel_count_ > 10 ? vel_[0] : 0.0,
                         vel_count_ > 10 ? vel_[1] : 0.0,
                         vel_count_ > 10 ? vel_[2] : 0.0};
    return {est_->p[0] + v[0] * lag, est_->p[1] + v[1] * lag, est_->p[2] + v[2] * lag};
  }

  std::vector<double> goalFrom(const std::vector<double> & p) const
  {
    const double off = face_half_ + standoff_;
    return {p[0] + approach_[0] * off, p[1] + approach_[1] * off, p[2] + approach_[2] * off};
  }

  template<typename FutureT>
  bool waitFor(FutureT & fut, std::chrono::milliseconds t)
  { return fut.wait_for(t) == std::future_status::ready; }

  void requestIk(const std::vector<double> & goal)
  {
    auto req = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
    req->ik_request.group_name = group_;
    req->ik_request.ik_link_name = ee_link_;
    req->ik_request.pose_stamped.header.frame_id = base_frame_;
    req->ik_request.pose_stamped.header.stamp = now();
    req->ik_request.pose_stamped.pose.position.x = goal[0];
    req->ik_request.pose_stamped.pose.position.y = goal[1];
    req->ik_request.pose_stamped.pose.position.z = goal[2];
    req->ik_request.pose_stamped.pose.orientation = q_tool_;
    req->ik_request.avoid_collisions = false;
    req->ik_request.robot_state.joint_state.name = aubo_demo::kJointNames;
    req->ik_request.robot_state.joint_state.position = q_.value_or(std::vector<double>(6, 0.0));

    ik_busy_ = true;
    ik_->async_send_request(req,
      [this](rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedFuture fut) {
        auto res = fut.get();
        if (res->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
          std::vector<double> q(6, 0.0);
          bool ok = true;
          for (size_t i = 0; i < aubo_demo::kJointNames.size(); ++i) {
            bool found = false;
            for (size_t k = 0; k < res->solution.joint_state.name.size(); ++k) {
              if (res->solution.joint_state.name[k] == aubo_demo::kJointNames[i]) {
                q[i] = res->solution.joint_state.position[k]; found = true; break;
              }
            }
            if (!found) { ok = false; break; }
          }
          if (ok) { std::lock_guard<std::mutex> lk(mtx_); q_ik_ = q; }
        }
        ik_busy_ = false;
      });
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
    if (!waitFor(fut, 2000ms)) { return {}; }
    auto res = fut.get();
    if (res->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
        res->pose_stamped.empty()) { return {}; }
    const auto & p = res->pose_stamped[0].pose.position;
    return {p.x, p.y, p.z};
  }

  void setState(State s, double t)
  {
    if (s == state_) { return; }
    RCLCPP_INFO(get_logger(),
      "  [迁移] %s -> %s   t=%.2fs  d=%.3f  r=%.3f R=%.3f r0=%.3f  2σ=%.3f",
      name(state_), name(s), t, d_, r_, R_, r0_, sigma_);
    transitions_.push_back({t, state_, s, d_});
    state_ = s;
    state_t0_ = t;
  }

  // ---------------- 启动 ----------------
  void bootstrap_()
  {
    RCLCPP_INFO(get_logger(), "等待关节状态与视觉观测 ...");
    ik_->wait_for_service(30s);
    fk_->wait_for_service(30s);
    const auto t0 = std::chrono::steady_clock::now();
    while (rclcpp::ok() && !(q_ && est_)) {
      if (std::chrono::steady_clock::now() - t0 > 120s) {
        RCLCPP_ERROR(get_logger(), "依赖没就绪");
        return;
      }
      std::this_thread::sleep_for(200ms);
    }
    RCLCPP_INFO(get_logger(),
      "分级跟踪启动：r=%.3f R=%.3f r0=%.3f Δ1=%.3f Δ2=%.3f，控制 %.0f Hz",
      r_, R_, r0_, delta1_, delta2_, rate_);

    start_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_), [this] { tick_(); });
  }

  // ---------------- 每周期 ----------------
  void tick_()
  {
    const double t = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_).count();
    if (t > duration_) { finish_(); return; }

    auto pred = predict(0.0);
    if (pred.empty() || !q_) { return; }

    // 距离：末端（正解，每 fk_every 周期一次）到预测目标
    if (sent_ % fk_every_ == 0) {
      auto ee = solveFk();
      if (!ee.empty()) { ee_ = ee; }
    }
    if (ee_) {
      d_ = std::sqrt(std::pow((*ee_)[0] - pred[0], 2) + std::pow((*ee_)[1] - pred[1], 2) +
                     std::pow((*ee_)[2] - pred[2], 2));
    }

    // 自适应缓冲带
    if (auto_buffer_) {
      const double speed = vel_count_ > 10
        ? std::sqrt(vel_[0] * vel_[0] + vel_[1] * vel_[1] + vel_[2] * vel_[2]) : 0.0;
      double buf = 2.0 * speed * (t_lat_ + t_servo_) + buffer_m_;
      buf = std::min(std::max(buf, buffer_min_), buffer_max_);
      R_ = r_ + buf;
    }

    // ---- 状态迁移（带连续确认）----
    if (state_ == State::Approach) {
      const bool ok = (d_ <= r_ && 2.0 * sigma_ <= delta1_);
      up_cnt_ = ok ? up_cnt_ + 1 : 0;
      if (up_cnt_ >= n_confirm_) { up_cnt_ = 0; setState(State::Follow, t); }
    } else if (state_ == State::Follow) {
      if (d_ <= r0_) {
        up_cnt_ = 0;
        setState(State::Extend, t);
      } else {
        // ★ 专利 S4：距离够远 **或** 预测不确定度超限，任一成立即退回
        const bool back = (d_ >= R_ || 2.0 * sigma_ > delta2_);
        down_cnt_ = back ? down_cnt_ + 1 : 0;
        if (down_cnt_ >= n_confirm_) { down_cnt_ = 0; setState(State::Approach, t); }
      }
    } else {
      if (d_ >= 2.0 * r0_ || (t - state_t0_) > extend_timeout_) {
        setState(State::Follow, t);
        down_cnt_ = 0;
      }
    }

    // ---- 逆解（异步，只保留一个在途）----
    if (!ik_busy_) { requestIk(goalFrom(pred)); }

    // ---- 下发：从实测关节平滑斜坡到最新 IK 解 ----
    const double dt = 1.0 / (state_ == State::Follow ? rate_ : approach_rate_);
    const int n = (state_ == State::Follow) ? 4 : 3;
    std::optional<std::vector<double>> qik;
    { std::lock_guard<std::mutex> lk(mtx_); if (q_ik_) { qik = *q_ik_; } }
    if (qik && q_) {
      trajectory_msgs::msg::JointTrajectory traj;
      traj.joint_names = aubo_demo::kJointNames;
      for (int k = 1; k <= n; ++k) {
        const double a = aubo_demo::smoothstep(static_cast<double>(k) / n);
        trajectory_msgs::msg::JointTrajectoryPoint pt;
        for (size_t j = 0; j < 6; ++j) {
          pt.positions.push_back((*q_)[j] + ((*qik)[j] - (*q_)[j]) * a);
        }
        pt.time_from_start = aubo_demo::makeDuration(k * dt);
        traj.points.push_back(pt);
      }
      pub_->publish(traj);
      ++sent_;
    }

    // ---- 记录 ----
    rows_.push_back({t, name(state_), d_ * 1000.0, 2.0 * sigma_ * 1000.0, R_ * 1000.0,
                     ee_ ? (*ee_)[0] : 0.0, ee_ ? (*ee_)[2] : 0.0, pred[0], pred[2]});
    if (sent_ % 60 == 0) {
      RCLCPP_INFO(get_logger(), "  t=%.1fs  模式=%s  d=%.0fmm  2σ=%.0fmm  R=%.0fmm",
        t, name(state_), d_ * 1000.0, 2.0 * sigma_ * 1000.0, R_ * 1000.0);
    }
  }

  void finish_()
  {
    timer_->cancel();
    int n_follow = 0, n_appr = 0;
    for (const auto & tr : transitions_) {
      if (std::get<2>(tr) == State::Follow) { ++n_follow; }
      if (std::get<2>(tr) == State::Approach) { ++n_appr; }
    }
    const double total = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_).count();
    RCLCPP_INFO(get_logger(), "结束：%d 周期（平均 %.1f Hz），迁移 %zu 次（进精段 %d，退粗段 %d）",
      sent_, sent_ / total, transitions_.size(), n_follow, n_appr);

    std::ofstream f(csv_path_);
    f << "t,state,d_mm,two_sigma_mm,R_mm,ee_x,ee_z,pred_x,pred_z\n";
    for (const auto & r : rows_) {
      f << std::get<0>(r) << "," << std::get<1>(r) << "," << std::get<2>(r) << ","
        << std::get<3>(r) << "," << std::get<4>(r) << "," << std::get<5>(r) << ","
        << std::get<6>(r) << "," << std::get<7>(r) << "," << std::get<8>(r) << "\n";
    }
    RCLCPP_INFO(get_logger(), "CSV 已写入 %s", csv_path_.c_str());
  }

  struct Est { double cap{0.0}; std::vector<double> p; };

  // ---- 参数 ----
  double r_, R_, r0_, delta1_, delta2_;
  bool auto_buffer_;
  double t_lat_, t_servo_, buffer_min_, buffer_max_, buffer_m_;
  int n_confirm_;
  double extend_timeout_, face_half_, standoff_;
  std::vector<double> approach_;
  geometry_msgs::msg::Quaternion q_tool_;
  double rate_, approach_rate_, duration_;
  int fk_every_;
  std::string csv_path_, base_frame_, ee_link_, group_;

  // ---- 状态 ----
  std::optional<std::vector<double>> q_, ee_, q_ik_;
  std::optional<Est> est_;
  double vel_[3] = {0.0, 0.0, 0.0};
  int vel_count_{0};
  double sigma_{0.0}, d_{1e9};
  State state_{State::Approach};
  double state_t0_{0.0};
  int up_cnt_{0}, down_cnt_{0};
  bool ik_busy_{false};
  int sent_{0};
  std::mutex mtx_;
  std::vector<std::tuple<double, State, State, double>> transitions_;
  std::vector<std::tuple<double, std::string, double, double, double, double, double,
                          double, double>> rows_;
  std::chrono::steady_clock::time_point start_;

  // ---- ROS ----
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_vis_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_;
  rclcpp::Client<moveit_msgs::srv::GetPositionFK>::SharedPtr fk_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread worker_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GradingTrack>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
