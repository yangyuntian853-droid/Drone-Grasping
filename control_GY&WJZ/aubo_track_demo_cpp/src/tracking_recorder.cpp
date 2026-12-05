#include <fstream>
#include <sstream>
#include <rclcpp/rclcpp.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <std_msgs/msg/string.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include "aubo_track_demo_cpp/common.hpp"
class Recorder:public rclcpp::Node{
public:
 Recorder():Node("tracking_recorder"){
  std::ifstream in("/home/aw/aubo_ws/src/aubo_description/urdf/aubo_i16_control.urdf");std::stringstream buffer;buffer<<in.rdbuf();
  KDL::Tree tree;if(!kdl_parser::treeFromString(buffer.str(),tree)||!tree.getChain("base_link","wrist3_Link",chain))throw std::runtime_error("FK unavailable");
  fk=std::make_unique<KDL::ChainFkSolverPos_recursive>(chain);
  controller.open("/tmp/controller_diagnostics.csv");controller.precision(12);
  controller<<"t,receive,ref_x,ref_y,ref_z,actual_x,actual_y,actual_z,max_q_error,phase";
  for(int i=0;i<6;++i)controller<<",ref_q"<<i<<",actual_q"<<i<<",ref_v"<<i<<",actual_v"<<i;
  controller<<'\n';
  vision.open("/tmp/vision_diagnostics.csv");vision.precision(12);vision<<"receive,capture,x,y,z\n";
  commands.open("/tmp/command_diagnostics.csv");commands.precision(12);commands<<"receive,point_time,points,phase\n";
  state=create_subscription<std_msgs::msg::String>("/approach/state",10,[this](std_msgs::msg::String::ConstSharedPtr m){phase=m->data;});
  cs=create_subscription<control_msgs::msg::JointTrajectoryControllerState>("/joint_trajectory_controller/controller_state",100,[this](control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr m){
   KDL::JntArray qr(6),qa(6);double error=0.;std::vector<size_t> indexes;
   for(int i=0;i<6;++i){auto it=std::find(m->joint_names.begin(),m->joint_names.end(),aubo_demo::kJointNames[i]);if(it==m->joint_names.end())return;
    size_t k=std::distance(m->joint_names.begin(),it);if(k>=m->reference.positions.size()||k>=m->feedback.positions.size())return;
    qr(i)=m->reference.positions[k];qa(i)=m->feedback.positions[k];indexes.push_back(k);error=std::max(error,std::abs(qr(i)-qa(i)));}
   KDL::Frame r,a;fk->JntToCart(qr,r);fk->JntToCart(qa,a);
   controller<<rclcpp::Time(m->header.stamp).seconds()<<','<<now().seconds()<<','<<r.p.x()<<','<<r.p.y()<<','<<r.p.z()<<','<<a.p.x()<<','<<a.p.y()<<','<<a.p.z()<<','<<error<<','<<phase;
   for(int i=0;i<6;++i){size_t k=indexes[i];controller<<','<<qr(i)<<','<<qa(i)<<','<<(k<m->reference.velocities.size()?m->reference.velocities[k]:0.)<<','<<(k<m->feedback.velocities.size()?m->feedback.velocities[k]:0.);}
   controller<<'\n';
  });
  vs=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("/vision/target",100,[this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m){auto&p=m->pose.pose.position;vision<<now().seconds()<<','<<rclcpp::Time(m->header.stamp).seconds()<<','<<p.x<<','<<p.y<<','<<p.z<<'\n';});
  ts=create_subscription<trajectory_msgs::msg::JointTrajectory>("/joint_trajectory_controller/joint_trajectory",100,[this](trajectory_msgs::msg::JointTrajectory::ConstSharedPtr m){if(m->points.empty())return;size_t k=m->points.size()>1?1:0;auto&d=m->points[k].time_from_start;commands<<now().seconds()<<','<<d.sec+d.nanosec*1e-9<<','<<m->points.size()<<','<<phase<<'\n';});
  timer=create_wall_timer(std::chrono::seconds(1),[this]{controller.flush();vision.flush();commands.flush();});
 }
private:
 KDL::Chain chain;std::unique_ptr<KDL::ChainFkSolverPos_recursive>fk;std::ofstream controller,vision,commands;std::string phase="INIT";
 rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr cs;
 rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr vs;
 rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr ts;
 rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state;rclcpp::TimerBase::SharedPtr timer;
};
int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Recorder>());rclcpp::shutdown();}
