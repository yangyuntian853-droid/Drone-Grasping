#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <thread>
#include "aubo_sdk/rpc.h"
#include "aubo_sdk/rtde.h"
#include "control_core.hpp"
using namespace arcs::aubo_sdk;using namespace arcs::common_interface;using namespace real_control;
using Clock=std::chrono::steady_clock;
static volatile std::sig_atomic_t quit=0;
static void signalHandler(int){quit=1;}
static double unixSeconds(){return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();}
static void check(int code,const char*name){if(code!=0)throw std::runtime_error(std::string(name)+" failed: "+std::to_string(code));}
static std::array<double,6> six(const std::vector<double>&v){if(v.size()!=6)throw std::runtime_error("expected six finite values");std::array<double,6>a;for(int i=0;i<6;++i){if(!std::isfinite(v[i]))throw std::runtime_error("nonfinite robot state");a[i]=v[i];}return a;}
static std::vector<double> vec(const std::array<double,6>&a){return {a.begin(),a.end()};}
struct Config{
 std::map<std::string,std::string> values;
 explicit Config(const char*file){std::ifstream f(file);if(!f)throw std::runtime_error("config missing");std::string s;while(std::getline(f,s)){auto p=s.find('#');if(p!=s.npos)s.resize(p);std::istringstream line(s);std::string k;if(line>>k){std::string v;std::getline(line,v);auto a=v.find_first_not_of(" \t\r\n"),b=v.find_last_not_of(" \t\r\n");if(a==v.npos)throw std::runtime_error("empty config value");values[k]=v.substr(a,b-a+1);}}}
 std::string text(std::string key)const{auto i=values.find(key);if(i==values.end()||i->second.empty())throw std::runtime_error("missing config: "+key);return i->second;}
 double number(std::string key)const{std::string s=text(key);size_t n;double v=std::stod(s,&n);if(!std::isfinite(v)||n!=s.size())throw std::runtime_error("bad config: "+key);return v;}
 std::array<double,6> tcp()const{std::istringstream s(text("expected_tcp"));std::vector<double>v;double x;while(s>>x)v.push_back(x);if(!s.eof())throw std::runtime_error("invalid expected_tcp");return six(v);}
 void workspace(V p)const{const char*lo[]={"xmin","ymin","zmin"};const char*hi[]={"xmax","ymax","zmax"};for(int i=0;i<3;++i){double a=number(lo[i]),b=number(hi[i]);if(a>=b||p[i]<a||p[i]>b)throw std::runtime_error("outside configured workspace");}}
};
struct Feedback{std::array<double,6>q{},pose{};V velocity{};RobotModeType mode=RobotModeType::NoController;SafetyModeType safety=SafetyModeType::Normal;RuntimeState runtime=RuntimeState::Stopped;Clock::time_point received{};bool valid=false;};
int main(int argc,char**argv){
 if(argc<3 || (std::string(argv[1])!="inspect"&&std::string(argv[1])!="track")){
  std::cout<<"aubo_control inspect controller.conf\naubo_control track controller.conf --execute\n";return 0;}
 bool execute=std::string(argv[1])=="track";if(execute&&(argc!=4||std::string(argv[3])!="--execute")){std::cerr<<"track requires --execute; inspect never sends motion\n";return 2;}
 std::signal(SIGINT,signalHandler);std::signal(SIGTERM,signalHandler);
 RpcClientPtr rpc;RtdeClientPtr rtde;RobotInterfacePtr robot;bool owned=false,moving=false;
 SOCKET socket=INVALID_SOCKET;bool sockets=false;int exit_code=0;double stop_acceleration=.5;
 // Declare feedback before RTDE so callback storage survives disconnect/unwind.
 std::mutex mutex;Feedback feedback;
 try{
  Config config(argv[2]);const char*user=std::getenv("AUBO_USER"),*password=std::getenv("AUBO_PASSWORD");
  if(!user||!password)throw std::runtime_error("set AUBO_USER and AUBO_PASSWORD in this process environment");
  rpc=std::make_shared<RpcClient>();check(rpc->setRequestTimeout(100),"setRequestTimeout");check(rpc->connect(config.text("controller_ip"),30004),"RPC connect");check(rpc->login(user,password),"RPC login");
  auto names=rpc->getRobotNames();std::string name=config.text("robot_name");if(std::find(names.begin(),names.end(),name)==names.end())throw std::runtime_error("configured robot_name not found");robot=rpc->getRobotInterface(name);
  auto limits=robot->getRobotConfig();auto minimum=six(limits->getJointMinPositions()),maximum=six(limits->getJointMaxPositions());
  auto vmax=six(limits->getJointMaxSpeeds()),amax=six(limits->getJointMaxAccelerations());auto tcp=six(limits->getTcpOffset());
  auto position=six(robot->getRobotState()->getJointPositions());
  std::cout<<"Connected robot: "<<name<<"; SDK 0.17.1 API\n";
  for(int i=0;i<6;++i){if(minimum[i]>=maximum[i]||vmax[i]<=0||amax[i]<=0)throw std::runtime_error("invalid controller limits");std::cout<<"J"<<i+1<<" q="<<position[i]<<" limits=["<<minimum[i]<<','<<maximum[i]<<"] vmax="<<vmax[i]<<" amax="<<amax[i]<<'\n';}
  stop_acceleration=std::min(.5,*std::min_element(amax.begin(),amax.end()));
  std::cout<<"TCP offset:";for(double x:tcp)std::cout<<' '<<x;std::cout<<'\n';
  if(!execute){rpc->logout();rpc->disconnect();return 0;}
  if(config.text("calibrated")!="true")throw std::runtime_error("TCP, payload, base frame and camera calibration must be configured before track");
  auto expected=config.tcp();for(int i=0;i<6;++i)if(std::abs(expected[i]-tcp[i])>1e-5)throw std::runtime_error("active TCP differs from commissioned TCP");
  double scale=config.number("speed_scale"),acc=config.number("acceleration_scale"),half=config.number("target_half");
  if(scale<=0||scale>.25||acc<=0||acc>.25||half<=0||half>.2)throw std::runtime_error("invalid commissioning scales or object size");
  for(int i=0;i<6;++i){vmax[i]=std::min(vmax[i]*scale,.3);amax[i]=std::min(amax[i]*acc,1.);}
  if(robot->getRobotState()->getRobotModeType()!=RobotModeType::Running||robot->getRobotState()->getSafetyModeType()!=SafetyModeType::Normal||!robot->getRobotState()->isWithinSafetyLimits())throw std::runtime_error("robot is not ready; prepare it using the teach pendant");
  if(rpc->getRuntimeMachine()->getStatus()!=RuntimeState::Stopped)throw std::runtime_error("another runtime is active; refusing takeover");
  rtde=std::make_shared<RtdeClient>();check(rtde->connect(config.text("controller_ip"),30010),"RTDE connect");check(rtde->login(user,password),"RTDE login");
  std::string prefix=config.text("rtde_prefix");std::vector<std::string>fields={prefix+"_actual_q",prefix+"_actual_TCP_pose",prefix+"_robot_mode",prefix+"_safety_mode","runtime_state"};
  auto maps=rtde->getOutputMaps();for(auto&f:fields)if(!maps.count(f))throw std::runtime_error("RTDE field unavailable: "+f);
  int topic=rtde->setTopic(false,fields,50,0);if(topic<0)throw std::runtime_error("RTDE recipe rejected");
  check(rtde->subscribe(topic,[&](InputParser&p){try{Feedback next;next.q=six(p.popVectorDouble());next.pose=six(p.popVectorDouble());next.mode=p.popRobotModeType();next.safety=p.popSafetyModeType();next.runtime=p.popRuntimeState();next.received=Clock::now();next.valid=true;
    std::lock_guard<std::mutex>lock(mutex);double dt=std::chrono::duration<double>(next.received-feedback.received).count();
    if(feedback.valid&&dt>.005&&dt<.1){for(int i=0;i<3;++i)next.velocity[i]=(next.pose[i]-feedback.pose[i])/dt;}
    feedback=next;
   }catch(...){std::lock_guard<std::mutex>lock(mutex);feedback.valid=false;}}),"RTDE subscribe");
  WSADATA data;if(WSAStartup(MAKEWORD(2,2),&data))throw std::runtime_error("Winsock init failed");sockets=true;
  socket=::socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP);if(socket==INVALID_SOCKET)throw std::runtime_error("UDP socket failed");
  sockaddr_in address{};address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);address.sin_port=htons(55001);
  if(bind(socket,reinterpret_cast<sockaddr*>(&address),sizeof(address))==SOCKET_ERROR){throw std::runtime_error("cannot bind loopback UDP 55001");}
  u_long nonblocking=1;if(ioctlsocket(socket,FIONBIO,&nonblocking))throw std::runtime_error("UDP nonblocking failed");
  std::ofstream log("aubo_control.csv");if(!log)throw std::runtime_error("cannot open log");log<<"unix,phase,vision_age,gap,tangent,speed_error,velocity_sync,approach_ready,cycle_s\n";
  Core core;Observation target;uint64_t last_seq=0;double last_capture=0;int frames=0;bool has_target=false,started=false;Clock::time_point last_packet{};
  auto reference=position;std::array<double,6>reference_velocity{};std::array<double,6>orientation{};
  auto deadline=Clock::now(),begin=deadline;double previous_wall=unixSeconds();
  std::cout<<"Waiting for live TARGET_V1 observations on 127.0.0.1:55001; Ctrl+C cancels\n";
  while(!quit){auto cycle=Clock::now();double now=unixSeconds();if(std::abs((now-previous_wall)-.02)>.5)throw std::runtime_error("host clock jumped");previous_wall=now;
   for(int i=0;i<32;++i){char packet[1024];int count=recv(socket,packet,sizeof(packet),0);if(count<0){if(WSAGetLastError()!=WSAEWOULDBLOCK)throw std::runtime_error("UDP receive failed");break;}
    try{auto o=parse(std::string(packet,count));if(o.sequence<=last_seq||o.capture<=last_capture||now-o.capture>.25||o.capture>now+.02)continue;
     if(!has_target||o.capture-last_capture>.25){frames=0;}
     last_seq=o.sequence;last_capture=o.capture;target=o;has_target=true;last_packet=cycle;++frames;
    }catch(const std::exception&){/* reject malformed observations; stale watchdog remains active */}}
   Feedback state;{std::lock_guard<std::mutex>lock(mutex);state=feedback;}
   bool fresh=state.valid&&std::chrono::duration<double>(cycle-state.received).count()<.10&&has_target&&now-target.capture<=.25&&std::chrono::duration<double>(cycle-last_packet).count()<.25;
   if(!fresh||frames<6){if(started)throw std::runtime_error("feedback/vision stale; session stopped");if(cycle-begin>std::chrono::seconds(30))throw std::runtime_error("no live calibrated input within 30 s");deadline+=std::chrono::milliseconds(20);std::this_thread::sleep_until(deadline);continue;}
   if(state.mode!=RobotModeType::Running||state.safety!=SafetyModeType::Normal)throw std::runtime_error("robot mode or safety state changed");
   V point={state.pose[0],state.pose[1],state.pose[2]};config.workspace(point);
   double alignment=dot(toolAxis(state.pose),{0,1,0});if(alignment<std::cos(8*3.141592653589793/180))throw std::runtime_error("TCP +Z must face base +Y before starting");
   auto predicted=target;predicted.p=add(target.p,mul(target.v,std::max(0.,now-target.capture)));config.workspace(predicted.p);
   if(!started){V pre=add(predicted.p,{0,-half-.08,0});if(norm(add(pre,mul(point,-1)))>.15)throw std::runtime_error("manually position TCP within 150 mm of the pretracking pose");
    for(double speed:robot->getRobotState()->getJointSpeeds())if(std::abs(speed)>.02)throw std::runtime_error("robot must be stationary on entry");
    reference=state.q;orientation=state.pose;check(rpc->getRuntimeMachine()->start(),"runtime start");owned=started=true;
   }else if(state.runtime!=RuntimeState::Running)throw std::runtime_error("runtime exited");
   core.R=core.r+std::clamp(2*norm(predicted.v)*(now-target.capture+.1)+.02,.05,.25);
   V goal=core.step(predicted,point,state.velocity,alignment,.02,half);config.workspace(goal);
   std::vector<double>pose={goal[0],goal[1],goal[2],orientation[3],orientation[4],orientation[5]};
   auto solved=robot->getRobotAlgorithm()->inverseKinematics(vec(reference),pose);if(std::get<1>(solved)!=0)throw std::runtime_error("IK failed");auto qgoal=six(std::get<0>(solved));
   for(int i=0;i<6;++i)if(qgoal[i]<minimum[i]||qgoal[i]>maximum[i]||std::abs(reference[i]-state.q[i])>.10)throw std::runtime_error("joint bounds or tracking-error guard");
   auto next=boundedStep(reference,qgoal,reference_velocity,vmax,amax,.02);
   for(int i=0;i<6;++i)if(next[i]<minimum[i]||next[i]>maximum[i])throw std::runtime_error("bounded step exceeds joint range");
   if(Clock::now()-cycle>std::chrono::milliseconds(18))throw std::runtime_error("control calculation exceeded servo budget; configure a measured backend first");
   if(quit)break;
   moving=true;check(robot->getMotionControl()->servoJoint(vec(next),0.,0.,.02,.1,100.),"servoJoint");reference=next;
   double elapsed=std::chrono::duration<double>(Clock::now()-cycle).count();
   log<<now<<','<<core.phase()<<','<<now-target.capture<<','<<core.gap_actual<<','<<core.tangent<<','<<core.speed_error<<','<<core.speed_ready<<','<<core.ready<<','<<elapsed<<'\n';
   deadline+=std::chrono::milliseconds(20);if(Clock::now()>deadline+std::chrono::milliseconds(5))throw std::runtime_error("servo deadline missed");std::this_thread::sleep_until(deadline);
  }
 }catch(const std::exception&e){std::cerr<<"Stopped: "<<e.what()<<'\n';exit_code=1;}
 if(moving&&robot){try{check(robot->getMotionControl()->stopJoint(stop_acceleration),"stopJoint");}catch(const std::exception&e){std::cerr<<"STOP NOT CONFIRMED: "<<e.what()<<"; verify on pendant\n";exit_code=1;}}
 if(owned&&rpc){try{check(rpc->getRuntimeMachine()->stop(),"runtime stop");}catch(...){std::cerr<<"runtime stop not confirmed\n";exit_code=1;}}
 if(rtde){try{rtde->disconnect();}catch(...){}}
 rtde.reset();
 if(rpc){try{rpc->disconnect();}catch(...){}}
 if(socket!=INVALID_SOCKET){closesocket(socket);}
 if(sockets){WSACleanup();}
 return exit_code;
}
