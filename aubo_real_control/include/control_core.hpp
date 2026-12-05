#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <stdexcept>
#include <string>
namespace real_control {
using V=std::array<double,3>;
inline V add(V a,V b){for(int i=0;i<3;++i)a[i]+=b[i];return a;}
inline V mul(V a,double k){for(auto&x:a)x*=k;return a;}
inline double dot(V a,V b){double x=0;for(int i=0;i<3;++i)x+=a[i]*b[i];return x;}
inline double norm(V a){return std::sqrt(dot(a,a));}
struct Observation{uint64_t sequence=0;double capture=0,sigma=0;V p{},v{},normal{};};
inline Observation parse(const std::string&line){
 std::istringstream s(line);std::string magic,seq,extra;Observation o;
 if(!(s>>magic>>seq>>o.capture>>o.p[0]>>o.p[1]>>o.p[2]>>o.v[0]>>o.v[1]>>o.v[2]>>o.sigma>>o.normal[0]>>o.normal[1]>>o.normal[2])||magic!="TARGET_V1"||s>>extra)
  throw std::runtime_error("bad TARGET_V1 packet");
 if(seq.empty()||seq.find_first_not_of("0123456789")!=std::string::npos)throw std::runtime_error("bad sequence");
 o.sequence=std::stoull(seq);
 for(double x:{o.capture,o.sigma,o.p[0],o.p[1],o.p[2],o.v[0],o.v[1],o.v[2],o.normal[0],o.normal[1],o.normal[2]})if(!std::isfinite(x))throw std::runtime_error("nonfinite observation");
 if(o.sigma<=0||o.sigma>.1||norm(o.v)>1.||norm(add(o.normal,{0,1,0}))>.05)throw std::runtime_error("invalid uncertainty, speed or -Y face normal");
 o.normal=mul(o.normal,1./norm(o.normal));
 return o;
}
inline V toolAxis(const std::array<double,6>&pose){double r=pose[3],p=pose[4],y=pose[5];return {
 std::cos(y)*std::sin(p)*std::cos(r)+std::sin(y)*std::sin(r),
 std::sin(y)*std::sin(p)*std::cos(r)-std::cos(y)*std::sin(r),std::cos(p)*std::cos(r)};}
struct Core {
 enum class State{Observe,Approach,Follow};State state=State::Observe;
 double r=.10,R=.15,gap=.08,dwell=0,speed_dwell=0;bool speed_ready=false,ready=false;
 int enter=0,exit=0;double gap_actual=0,tangent=0,speed_error=0;
 void reset(){state=State::Observe;dwell=speed_dwell=0;ready=speed_ready=false;enter=exit=0;}
 V step(const Observation&o,V position,V velocity,double alignment,double dt,double half){
  V face=add(o.p,mul(o.normal,half)),delta=add(face,mul(position,-1));
  double d=norm(delta);if(state==State::Observe)state=State::Approach;
  if(state==State::Approach){enter=(d<=r&&2*o.sigma<=.025)?enter+1:0;if(enter>=2){state=State::Follow;enter=0;}}
  else if(state==State::Follow){exit=(d>=R||2*o.sigma>.045)?exit+1:0;if(exit>=2){state=State::Approach;exit=0;}}
  V inward=mul(o.normal,-1);gap_actual=dot(delta,inward);V te=add(delta,mul(inward,-gap_actual));
  tangent=norm(te);speed_error=norm(add(velocity,mul(o.v,-1)));
  bool fine=state==State::Follow;
  speed_dwell=(fine&&speed_error<.05&&2*o.sigma<.025)?speed_dwell+dt:0.;speed_ready=speed_dwell>=.25;
  bool sync=fine&&speed_error<.05&&tangent<.012&&std::abs(gap_actual-gap)<.01&&alignment>std::cos(8*3.141592653589793/180)&&2*o.sigma<.025;
  dwell=sync?dwell+dt:0;ready=dwell>=.25;
  V goal=add(face,mul(o.normal,gap));
  if(!fine)return goal;
  V command=add(add(o.v,mul(add(goal,mul(position,-1)),4)),mul(add(o.v,mul(velocity,-1)),2));
  double clearance=gap_actual-2*o.sigma-.03*std::sqrt(std::max(0.,1-alignment*alignment));
  double limit=std::min(.16,std::sqrt(.035*.035+.8*std::max(0.,clearance-.005)));
  if(!ready&&clearance<.035)limit=-std::min(.06,3*(.035-clearance));
  double closing=dot(add(command,mul(o.v,-1)),inward);if(closing>limit)command=add(command,mul(inward,limit-closing));
  if(norm(command)>.15)command=mul(command,.15/norm(command));
  return add(position,mul(command,.02));
 }
 const char*phase()const{if(state==State::Observe)return "OBSERVE";if(state==State::Approach)return "APPROACH";if(ready)return "SYNC_READY";if(speed_ready)return "VELOCITY_SYNCHRONIZED";return "MATCH_SPEED";}
};
inline std::array<double,6> boundedStep(const std::array<double,6>&from,const std::array<double,6>&goal,
 std::array<double,6>&velocity,const std::array<double,6>&vmax,const std::array<double,6>&amax,double dt){
 auto result=from;for(int i=0;i<6;++i){if(!std::isfinite(goal[i])||vmax[i]<=0||amax[i]<=0||dt<=0)throw std::runtime_error("bad joint command");
 double desired=std::clamp((goal[i]-from[i])/dt,-vmax[i],vmax[i]);
 velocity[i]=std::clamp(desired,velocity[i]-amax[i]*dt,velocity[i]+amax[i]*dt);result[i]+=velocity[i]*dt;}return result;
}
}
