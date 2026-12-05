#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
namespace aubo_demo {
struct SurfaceTracker {
  double gap_reference=.08, dwell=0.,speed_dwell=0.; bool ready=false,speed_ready=false;
  double gap=0.,tangent_error=0.,speed_error=0.,closing=0.;
  void reset(){gap_reference=.08;dwell=speed_dwell=0.;ready=speed_ready=false;}
  Eigen::Vector3d update(double dt,const Eigen::Vector3d& tool,
      const Eigen::Vector3d& tool_velocity,const Eigen::Vector3d& surface,
      const Eigen::Vector3d& target_velocity,const Eigen::Vector3d& outward,
      double alignment,double sigma,bool fresh,bool allow_close,double final_gap){
    Eigen::Vector3d inward=-outward, displacement=surface-tool;
    gap=displacement.dot(inward);
    Eigen::Vector3d tangent=displacement-gap*inward;
    tangent_error=tangent.norm();speed_error=(tool_velocity-target_velocity).norm();
    closing=(tool_velocity-target_velocity).dot(inward);
    speed_dwell=(fresh && speed_error<.05 && 2*sigma<.025)?speed_dwell+dt:0.;
    speed_ready=speed_dwell>=.25;
    bool synchronized=fresh && tangent_error<.012 && speed_error<.05 &&
      std::abs(gap-gap_reference)<.010 && alignment>std::cos(8.*3.141592653589793/180.) && 2*sigma<.025;
    dwell=synchronized?dwell+dt:0.;ready=dwell>=.25;
    if(allow_close && ready)gap_reference=std::max(final_gap,gap_reference-.035*dt);
    Eigen::Vector3d desired=target_velocity+4.*(displacement-gap_reference*inward)
      +2.*(target_velocity-tool_velocity);
    double clearance=gap-2*sigma-.03*std::sqrt(std::max(0.,1-alignment*alignment));
    double limit=std::min(.16,std::sqrt(.035*.035+.8*std::max(0.,clearance-.005)));
    if(!ready && clearance<.035)limit=-std::min(.06,3.*(.035-clearance));
    double commanded_closing=(desired-target_velocity).dot(inward);
    if(commanded_closing>limit)desired-=(commanded_closing-limit)*inward;
    // Tracking task and physical seal confirmation remain separate.
    if(!fresh){ready=false;dwell=0.;return Eigen::Vector3d::Zero();}
    if(desired.norm()>.45)desired*=.45/desired.norm();
    return desired;
  }
};
}
