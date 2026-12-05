// Visual observations only; no target simulator state or pendulum parameters.
#include <fstream>
#include <optional>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include "aubo_track_demo_cpp/common.hpp"
#include "aubo_track_demo_cpp/visual_filter.hpp"
#include "aubo_track_demo_cpp/surface_tracker.hpp"

class GradingTrack : public rclcpp::Node {
  using V3=Eigen::Vector3d;
  using IK=moveit_msgs::srv::GetPositionIK;
public:
  GradingTrack():Node("grading_track") {
    r_=param("r",.100); R_=param("R",.150); r0_=param("r0",.030);
    d1_=param("delta1",.0175); d2_=param("delta2",.035);
    rate_=param("control_rate",30.); coarse_rate_=param("approach_rate",15.);
    duration_=param("duration",18.); stale_=param("vision_timeout",.25);
    half_=param("face_half",.03); standoff_=param("standoff",.010);
    speed_scale_=param("speed_scale",1.0); acceleration_scale_=param("acceleration_scale",1.0);
    diagnostic_accel_=param("diagnostic_acceleration_multiplier",1.0);
    if(!std::isfinite(diagnostic_accel_) || diagnostic_accel_<1. || diagnostic_accel_>4. ||
       (diagnostic_accel_>1. && !get_parameter("use_sim_time").as_bool()))
      throw std::runtime_error("diagnostic acceleration multiplier requires simulation and range [1,4]");
    vmax_=declare_parameter<std::vector<double>>("joint_velocity_limits",
      std::vector<double>(aubo_demo::kVmax.begin(),aubo_demo::kVmax.end()));
    amax_=declare_parameter<std::vector<double>>("joint_acceleration_limits",
      std::vector<double>(aubo_demo::kAmax.begin(),aubo_demo::kAmax.end()));
    if(vmax_.size()!=6 || amax_.size()!=6 || !std::isfinite(speed_scale_) || !std::isfinite(acceleration_scale_) ||
       speed_scale_<=0 || speed_scale_>1 || acceleration_scale_<=0 || acceleration_scale_>1)
      throw std::runtime_error("six joint limits and scales in (0,1] required");
    for(int i=0;i<6;++i){
      if(!std::isfinite(vmax_[i]) || !std::isfinite(amax_[i]) || vmax_[i]<=0 || amax_[i]<=0 ||
         vmax_[i]>aubo_demo::kVmax[i]+1e-6 || amax_[i]>aubo_demo::kAmax[i]+1e-6)
        throw std::runtime_error("joint limits exceed the selected i16 simulation profile");
      vmax_[i]*=speed_scale_;amax_[i]*=acceleration_scale_;
    }
    lead_=param("prediction_lead",.025); ik_age_=param("ik_max_age",.15);
    auto_buffer_=declare_parameter<bool>("auto_buffer",true);
    bmin_=param("buffer_min",.05); bmax_=param("buffer_max",.25); margin_=param("buffer_m",.02);
    servo_delay_=param("t_servo",.10);
    confirm_=declare_parameter<int>("n_confirm",2); lock_frames_=declare_parameter<int>("lock_frames",6);
    extend_timeout_=param("extend_timeout",.8);
    base_=declare_parameter<std::string>("base_frame","base_link");
    ee_=declare_parameter<std::string>("ee_link","wrist3_Link");
    group_=declare_parameter<std::string>("group_name","aubo_arm");
    allow_close_=declare_parameter<bool>("enable_final_approach",false);
    auto direction=declare_parameter<std::vector<double>>("approach_dir",{0.,-1.,0.});
    if(direction.size()!=3) throw std::runtime_error("approach_dir needs three elements");
    approach_=V3(direction[0],direction[1],direction[2]);
    if(approach_.norm()<1e-6) throw std::runtime_error("zero approach_dir");
    approach_.normalize();
    orientation_=aubo_demo::toolOrientation(-approach_.x(),-approach_.y(),-approach_.z());
    if(!(r0_>0 && r0_<r_ && r_<R_ && d1_>0 && d1_<d2_ && rate_>0 && coarse_rate_>0 &&
         bmin_>0 && bmax_>=bmin_ && confirm_>0 && lock_frames_>=2))
      throw std::runtime_error("invalid thresholds or rates");
    std::string urdf=declare_parameter<std::string>("robot_description","");
    KDL::Tree tree;
    if(!kdl_parser::treeFromString(urdf,tree) || !tree.getChain(base_,ee_,chain_) || chain_.getNrOfJoints()!=6)
      throw std::runtime_error("robot_description does not contain six-joint chain");
    fk_=std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    jacobian_=std::make_unique<KDL::ChainJntToJacSolver>(chain_);
    feedforward_=param("velocity_feedforward",0.0);
    filter_.acceleration_noise=param("target_acceleration_noise",.8);
    auto csv=declare_parameter<std::string>("csv_path","/tmp/grading_track.csv");
    log_.open(csv); if(!log_) throw std::runtime_error("cannot open CSV "+csv);
    diagnostic_.open("/tmp/grading_diagnostics.csv");diagnostic_.precision(12);
    diagnostic_<<"t,dt,px,py,pz,vx,vy,vz,ee_x,ee_y,ee_z,ee_vx,ee_vy,ee_vz,scale";
    for(int i=0;i<6;++i)diagnostic_<<",raw"<<i<<",limited"<<i<<",ref"<<i<<",actual"<<i<<",vel"<<i;
    diagnostic_<<'\n';
    log_<<"t,state,d_mm,two_sigma_mm,R_mm,vision_age_s,locked,ee_x,ee_y,ee_z,pred_x,pred_y,pred_z,ik_ok,gap_mm,tangent_mm,speed_error_mps,closing_mps,sync_ready,phase\n";
    pub_=create_publisher<trajectory_msgs::msg::JointTrajectory>("/joint_trajectory_controller/joint_trajectory",10);
    state_pub_=create_publisher<std_msgs::msg::String>("/approach/state",10);
    sync_pub_=create_publisher<std_msgs::msg::Bool>("/tracking/sync_ready",10);
    velocity_sync_pub_=create_publisher<std_msgs::msg::Bool>("/tracking/velocity_synchronized",10);
    ik_=create_client<IK>("/compute_ik");
    joints_=create_subscription<sensor_msgs::msg::JointState>("/joint_states",10,[this](sensor_msgs::msg::JointState::ConstSharedPtr m){
      std::vector<double> q;
      for(auto & name:aubo_demo::kJointNames) {
        auto it=std::find(m->name.begin(),m->name.end(),name);
        if(it==m->name.end()) return;
        size_t i=std::distance(m->name.begin(),it);
        if(i>=m->position.size() || !std::isfinite(m->position[i])) return;
        q.push_back(m->position[i]);
      }
      q_=q; joint_stamp_=now().seconds();
      qdot_.assign(6,0.);velocity_valid_=true;
      for(size_t i=0;i<6;++i){auto it=std::find(m->name.begin(),m->name.end(),aubo_demo::kJointNames[i]);
        size_t k=std::distance(m->name.begin(),it);
        if(k>=m->velocity.size() || !std::isfinite(m->velocity[k])){velocity_valid_=false;break;}
        qdot_[i]=m->velocity[k];}
    });
    vision_=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("/vision/target",10,[this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m){
      double t=rclcpp::Time(m->header.stamp).seconds();
      if(m->header.frame_id!=base_ || now().seconds()-t>stale_ || t>now().seconds()+.02) return;
      Eigen::Matrix3d covariance;
      for(int i=0;i<3;++i) for(int j=0;j<3;++j) covariance(i,j)=m->pose.covariance[i*6+j];
      auto &p=m->pose.pose.position;
      if(filter_.stamp>=0 && t-filter_.stamp>stale_) { filter_.reset(); invalidateIk(); }
      if(filter_.update(t,V3(p.x,p.y,p.z),covariance)) ++accepted_;
      else ++rejected_;
    });
    // All callbacks use the default mutually exclusive group. No callback blocks
    // or shares mutable state with worker threads; FK is local, IK asynchronous.
    timer_=create_wall_timer(std::chrono::duration<double>(1./rate_),[this]{tick();});
    RCLCPP_INFO(get_logger(),"RGB-D + capture-time KF + double-threshold control ready");
  }
private:
  double param(const std::string&n,double v){return declare_parameter<double>(n,v);}
  static const char* name(aubo_demo::Grade s){
    switch(s){case aubo_demo::Grade::Observe:return "OBSERVE";case aubo_demo::Grade::Approach:return "APPROACH";
      case aubo_demo::Grade::Follow:return "FOLLOW";default:return "EXTEND";}
  }
  void invalidateIk(){
    ++generation_;qik_.reset();
    if(busy_){ik_->remove_pending_request(request_id_);busy_=false;}
  }
  void hold(){
    if(!q_)return;
    trajectory_msgs::msg::JointTrajectory msg;msg.joint_names=aubo_demo::kJointNames;
    trajectory_msgs::msg::JointTrajectoryPoint p;p.positions=*q_;p.time_from_start=aubo_demo::makeDuration(.15);
    msg.points.push_back(p);pub_->publish(msg);vel_command_.assign(6,0.);
  }
  void request(const V3& goal,double t){
    auto req=std::make_shared<IK::Request>();auto & ir=req->ik_request;
    ir.group_name=group_;ir.ik_link_name=ee_;ir.pose_stamped.header.frame_id=base_;ir.pose_stamped.header.stamp=now();
    ir.pose_stamped.pose.position.x=goal.x();ir.pose_stamped.pose.position.y=goal.y();ir.pose_stamped.pose.position.z=goal.z();
    ir.pose_stamped.pose.orientation=orientation_;ir.avoid_collisions=true;
    ir.robot_state.joint_state.name=aubo_demo::kJointNames;ir.robot_state.joint_state.position=*q_;
    busy_=true;request_time_=t; auto gen=++generation_;
    auto pending=ik_->async_send_request(req,[this,t,gen](rclcpp::Client<IK>::SharedFuture f){
      if(gen!=generation_)return;
      busy_=false;auto res=f.get();
      if(res->error_code.val!=1 || now().seconds()-t>ik_age_) {qik_.reset();return;}
      std::vector<double> q;
      for(auto &n:aubo_demo::kJointNames){
        auto &js=res->solution.joint_state;auto it=std::find(js.name.begin(),js.name.end(),n);
        if(it==js.name.end())return;size_t i=std::distance(js.name.begin(),it);
        if(i>=js.position.size() || !std::isfinite(js.position[i]))return;q.push_back(js.position[i]);
      }
      qik_=q;solution_time_=t;
    });
    request_id_=pending.request_id;
  }
  void tick(){
    double t=now().seconds();
    if(last_tick_>=0 && t<last_tick_){filter_.reset();invalidateIk();tracker_.reset();servo_reference_.clear();start_=-1.;last_tick_=-1.;}
    if(last_tick_>=0 && t-last_tick_<1./rate_)return; // same simulation-time cadence at any RTF
    double dt=last_tick_<0?1./rate_:std::min(.1,t-last_tick_);last_tick_=t;
    if(!q_)return;
    if(start_<0)start_=t;
    if(t-start_>=duration_){hold();diagnostic_.flush();tracker_.reset();std_msgs::msg::Bool ready;ready.data=false;sync_pub_->publish(ready);
      velocity_sync_pub_->publish(ready);
      std_msgs::msg::String finished;finished.data="FINISHED";state_pub_->publish(finished);log_.flush();timer_->cancel();
      RCLCPP_INFO(get_logger(),"Finished: accepted=%d rejected=%d; CSV flushed",accepted_,rejected_);return;}
    if(busy_ && t-request_time_>ik_age_){ik_->remove_pending_request(request_id_);busy_=false;invalidateIk();}
    KDL::JntArray q(6);for(int i=0;i<6;++i)q(i)=(*q_)[i];KDL::Frame frame;
    if(fk_->JntToCart(q,frame)<0)return;
    V3 tool(frame.p.x(),frame.p.y(),frame.p.z()),p=V3::Zero(),v=V3::Zero();double sigma=1.;
    double age=filter_.stamp<0?1e6:t-filter_.stamp;
    bool valid=filter_.predict(t+lead_,p,v,sigma);
    bool locked=valid && age<=stale_ && t-joint_stamp_<.25 && filter_.frames>=lock_frames_;
    // d is distance to the estimated near-side surface, not cube center:
    // a 60 mm cube otherwise makes r0=30 mm physically unreachable.
    double distance=valid?(tool-(p+approach_*half_)).norm():1e3;
    double buffer=std::clamp(2.*v.norm()*(std::max(0.,age)+servo_delay_)+margin_,bmin_,bmax_);
    double outer=auto_buffer_?r_+buffer:R_;
    auto previous=switch_.state;
    switch_.update(t,locked,distance,2*sigma,r_,outer,-1.,d1_,d2_,confirm_,extend_timeout_);
    if(previous!=switch_.state){
      RCLCPP_INFO(get_logger(),"[STATE] %s -> %s d=%.1fmm 2sigma=%.1fmm age=%.3fs",
        name(previous),name(switch_.state),distance*1000,2*sigma*1000,age);
      tracker_.reset();
      servo_reference_.clear();
      if(switch_.state==aubo_demo::Grade::Observe){hold();invalidateIk();filter_.frames=0;}
    }
    std_msgs::msg::String state;
    bool active=switch_.state!=aubo_demo::Grade::Observe;
    double period=1./(switch_.state==aubo_demo::Grade::Approach?coarse_rate_:rate_);
    bool fine=switch_.state==aubo_demo::Grade::Follow;
    if(active && !fine && !busy_ && ik_->service_is_ready() && t-last_request_>=period){
      request(p+approach_*(half_+.08),t);last_request_=t;
    }
    std::string phase=name(switch_.state);
    if(fine && locked && velocity_valid_){
      KDL::Jacobian jac(6);jacobian_->JntToJac(q,jac);
      Eigen::Matrix<double,6,1> measured;
      for(int i=0;i<6;++i)measured[i]=qdot_[i];
      Eigen::Vector3d actual_velocity=(jac.data*measured).head<3>();
      Eigen::Vector3d tool_axis(frame.M(0,2),frame.M(1,2),frame.M(2,2));
      double alignment=tool_axis.dot(-approach_);
      // Use the current-time prediction for relative speed; lead is for references only.
      V3 current,velocity;double current_sigma;
      bool current_valid=filter_.predict(t,current,velocity,current_sigma);
      if(!current_valid){tracker_.reset();hold();return;}
      V3 surface=current+approach_*half_;
      Eigen::Matrix<double,6,1> twist;
      twist.head<3>()=tracker_.update(dt,tool,actual_velocity,surface,velocity,approach_,alignment,
        current_sigma,age<=stale_,allow_close_,standoff_);
      // Match the face normal, leaving rotation about the tool axis free.
      // Constraining an arbitrary roll consumes motion near wrist singularities.
      V3 rotation_error=tool_axis.cross(-approach_);
      for(int i=0;i<3;++i)twist[i+3]=std::clamp(4.*rotation_error[i],-.5,.5);
      Eigen::Matrix<double,6,6> task_jacobian=jac.data;
      task_jacobian.bottomRows<3>()=(Eigen::Matrix3d::Identity()-tool_axis*tool_axis.transpose())*jac.data.bottomRows<3>();
      auto desired=aubo_demo::dampedVelocity(task_jacobian,twist,.01);
      auto raw_desired=desired;
      double scale=1.;for(int i=0;i<6;++i)scale=std::min(scale,vmax_[i]/std::max(std::abs(desired[i]),1e-9));
      desired*=scale;
      trajectory_msgs::msg::JointTrajectory msg;msg.joint_names=aubo_demo::kJointNames;
      // Cubic endpoint velocities preserve a moving reference instead of repeated stops.
      trajectory_msgs::msg::JointTrajectoryPoint start,end;
      if(servo_reference_.empty())servo_reference_=*q_;
      diagnostic_<<t<<','<<dt<<','<<current.x()<<','<<current.y()<<','<<current.z()<<','<<velocity.x()<<','<<velocity.y()<<','<<velocity.z()<<','
        <<tool.x()<<','<<tool.y()<<','<<tool.z()<<','<<actual_velocity.x()<<','<<actual_velocity.y()<<','<<actual_velocity.z()<<','<<scale;
      start.positions=servo_reference_;start.velocities=vel_command_;start.time_from_start=aubo_demo::makeDuration(.001);
      for(int i=0;i<6;++i){
        double vel=std::clamp(desired[i],vel_command_[i]-amax_[i]*diagnostic_accel_*dt,vel_command_[i]+amax_[i]*diagnostic_accel_*dt);
        vel_command_[i]=vel;
        servo_reference_[i]=std::clamp(servo_reference_[i]+vel*dt,(*q_)[i]-.12,(*q_)[i]+.12);
        diagnostic_<<','<<raw_desired[i]<<','<<vel<<','<<servo_reference_[i]<<','<<(*q_)[i]<<','<<qdot_[i];
        end.positions.push_back(servo_reference_[i]+vel*.06);end.velocities.push_back(vel);
      }
      end.time_from_start=aubo_demo::makeDuration(.061);
      // JTC requires zero terminal velocity. Keep a moving intermediate point
      // and a bounded braking tail if no replacement command arrives.
      double brake=.20;
      for(int i=0;i<6;++i)brake=std::max(brake,std::abs(vel_command_[i])/amax_[i]);
      trajectory_msgs::msg::JointTrajectoryPoint stop;
      for(int i=0;i<6;++i){stop.positions.push_back(end.positions[i]+.5*vel_command_[i]*brake);stop.velocities.push_back(0.);}
      stop.time_from_start=aubo_demo::makeDuration(.061+brake);
      msg.points={start,end,stop};pub_->publish(msg);
      diagnostic_<<'\n';
      phase=tracker_.ready?"SYNC_READY":(tracker_.speed_ready?"VELOCITY_SYNCHRONIZED":"MATCH_SPEED");
      if(allow_close_ && tracker_.gap_reference<.079)phase=tracker_.ready?"SOFT_APPROACH":"MATCH_SPEED";
      if(tracker_.ready && tracker_.gap_reference<=standoff_+.001)phase="SUCTION_APPROACH_READY";
    } else if(active && !fine && qik_ && t-solution_time_<=ik_age_ && t-last_send_>=period){
      // One bounded segment from measured position. Coarse really publishes at
      // approach_rate; fine/extend at control_rate, rather than just changing dt.
      double command_dt=std::clamp(t-last_send_,period,.1);last_send_=t;
      double horizon=std::max(.12,3.*period);
      // Differential IK feedforward matches the observed target velocity.
      // Position-only interpolation otherwise introduces about one horizon
      // of following lag even with correct camera latency compensation.
      KDL::Jacobian jac(6);jacobian_->JntToJac(q,jac);
      Eigen::Matrix<double,6,1> twist=Eigen::Matrix<double,6,1>::Zero();
      twist.head<3>()=v;
      auto ff=aubo_demo::dampedVelocity(jac.data,twist);
      trajectory_msgs::msg::JointTrajectory msg;msg.joint_names=aubo_demo::kJointNames;
      trajectory_msgs::msg::JointTrajectoryPoint point;
      for(int i=0;i<6;++i){
        double desired=std::clamp(((*qik_)[i]-(*q_)[i])/horizon+feedforward_*ff[i],-vmax_[i],vmax_[i]);
        double dv=amax_[i]*command_dt;
        double vel=std::clamp(desired,vel_command_[i]-dv,vel_command_[i]+dv);
        vel_command_[i]=vel;point.positions.push_back((*q_)[i]+vel*horizon);
      }
      point.time_from_start=aubo_demo::makeDuration(horizon);msg.points.push_back(point);pub_->publish(msg);
    } else if(active && (fine || !qik_ || t-solution_time_>ik_age_)) {tracker_.reset();servo_reference_.clear();hold();}
    state.data=phase;state_pub_->publish(state);
    std_msgs::msg::Bool ready;ready.data=fine && locked && tracker_.ready;sync_pub_->publish(ready);
    ready.data=fine && locked && tracker_.speed_ready;velocity_sync_pub_->publish(ready);
    if(phase!=last_phase_){RCLCPP_INFO(get_logger(),"[PHASE] %s gap=%.1fmm tangent=%.1fmm speed_error=%.3fm/s",
      phase.c_str(),tracker_.gap*1000,tracker_.tangent_error*1000,tracker_.speed_error);last_phase_=phase;}
    log_<<t-start_<<','<<name(switch_.state)<<','<<distance*1000<<','<<2*sigma*1000<<','<<outer*1000<<','<<age<<','<<locked<<','
      <<tool.x()<<','<<tool.y()<<','<<tool.z()<<','<<p.x()<<','<<p.y()<<','<<p.z()<<','<<(qik_?1:0)<<','
      <<tracker_.gap*1000<<','<<tracker_.tangent_error*1000<<','<<tracker_.speed_error<<','<<tracker_.closing<<','<<tracker_.ready<<','<<phase<<'\n';
  }
  aubo_demo::VisualFilter filter_;aubo_demo::GradeSwitch switch_;
  aubo_demo::SurfaceTracker tracker_;bool allow_close_,velocity_valid_=false;
  std::vector<double> qdot_=std::vector<double>(6,0.);std::string last_phase_;
  std::vector<double> servo_reference_;
  std::ofstream diagnostic_;
  double diagnostic_accel_=1.;
  KDL::Chain chain_;std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jacobian_;double feedforward_;
  std::optional<std::vector<double>> q_,qik_;std::vector<double> vel_command_=std::vector<double>(6,0.);
  V3 approach_;geometry_msgs::msg::Quaternion orientation_;
  std::string base_,ee_,group_;std::ofstream log_;
  std::vector<double> vmax_,amax_;double speed_scale_,acceleration_scale_;
  double r_,R_,r0_,d1_,d2_,rate_,coarse_rate_,duration_,stale_,half_,standoff_,lead_,ik_age_;
  double bmin_,bmax_,margin_,servo_delay_,extend_timeout_;bool auto_buffer_;
  double last_tick_=-1.,start_=-1.,joint_stamp_=0.,last_request_=-1e6,last_send_=-1e6,solution_time_=0.,request_time_=0.;
  int confirm_,lock_frames_,accepted_=0,rejected_=0;uint64_t generation_=0;int64_t request_id_=0;bool busy_=false;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr vision_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr sync_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr velocity_sync_pub_;
  rclcpp::Client<IK>::SharedPtr ik_;rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<GradingTrack>());rclcpp::shutdown();}
