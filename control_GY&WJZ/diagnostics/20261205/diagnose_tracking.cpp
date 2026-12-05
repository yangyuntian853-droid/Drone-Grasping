#include <fstream>
#include <sstream>
#include <iostream>
#include <map>
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <Eigen/Dense>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
struct CSV{
 std::map<std::string,int>h;std::vector<std::vector<std::string>>r;
 CSV(std::string path){std::ifstream f(path);std::string line,s;std::getline(f,line);std::stringstream head(line);int i=0;while(std::getline(head,s,','))h[s]=i++;
 while(std::getline(f,line)){std::vector<std::string> row;std::stringstream ss(line);while(std::getline(ss,s,','))row.push_back(s);if(row.size()==h.size())r.push_back(row);}}
 double n(size_t i,std::string c)const{return std::stod(r.at(i).at(h.at(c)));}
 std::string s(size_t i,std::string c)const{return r.at(i).at(h.at(c));}
};
struct Series{std::vector<double>t;std::vector<Eigen::Vector3d>p;
 Eigen::Vector3d at(double x)const{auto it=std::lower_bound(t.begin(),t.end(),x);size_t k=it-t.begin();if(k==0)return p.front();if(k>=t.size())return p.back();double a=(x-t[k-1])/(t[k]-t[k-1]);return p[k-1]*(1-a)+p[k]*a;}
};
double quantile(std::vector<double> v,double f){if(v.empty())return 0;std::sort(v.begin(),v.end());return v[(size_t)(f*(v.size()-1))];}
double rms(const std::vector<double>&v){double sum=0;for(double x:v)sum+=x*x;return v.empty()?0:std::sqrt(sum/v.size());}
void metric(std::string name,double x){std::cout<<name<<','<<x<<'\n';}
std::pair<double,double> harmonic(const Series&s,double lo,double hi){Eigen::Matrix3d A=Eigen::Matrix3d::Zero();Eigen::Vector3d b=Eigen::Vector3d::Zero();double w=std::sqrt(9.81/.65);
 for(size_t i=0;i<s.t.size();++i){double t=s.t[i];if(t<lo||t>hi)continue;Eigen::Vector3d v(std::sin(w*t),std::cos(w*t),1.);A+=v*v.transpose();b+=v*s.p[i].x();}Eigen::Vector3d fit=A.ldlt().solve(b);return {std::hypot(fit[0],fit[1]),std::atan2(fit[1],fit[0])};}
Series series(const CSV&c,std::string time,std::string x,std::string y,std::string z){Series s;for(size_t i=0;i<c.r.size();++i){s.t.push_back(c.n(i,time));s.p.emplace_back(c.n(i,x),c.n(i,y),c.n(i,z));}return s;}
int main(int argc,char**argv){if(argc<2)return 1;std::string dir=argv[1];
 CSV d(dir+"/grading_diagnostics.csv"),c(dir+"/controller_diagnostics.csv"),vis(dir+"/vision_diagnostics.csv"),tr(dir+"/swing_truth.csv"),cmd(dir+"/command_diagnostics.csv");
 if(d.r.empty()||c.r.empty()||tr.r.empty())return 2;
 auto truth=series(tr,"t","x","y","z");auto prediction=series(d,"t","px","py","pz");auto ee=series(d,"t","ee_x","ee_y","ee_z");auto cr=series(c,"t","ref_x","ref_y","ref_z");auto ca=series(c,"t","actual_x","actual_y","actual_z");
 double lo=d.n(0,"t")+3.,hi=d.n(d.r.size()-1,"t");metric("window_start_s",lo);metric("window_end_s",hi);
 KDL::Tree tree;kdl_parser::treeFromFile("/home/aw/aubo_ws/src/aubo_description/urdf/aubo_i16_control.urdf",tree);KDL::Chain chain;tree.getChain("base_link","wrist3_Link",chain);KDL::ChainFkSolverPos_recursive fk(chain);Series sr;
 std::vector<double> predError,eeError,servoError,controllerError,dt,qdError,visionError,latency,ctrPeriod,cmdPeriod,velRatio,rawRatios,uncompensated,velocityPrediction,actualRelativeVelocity;double vsat=0,asat=0,clip=0,N=0;double vmax[6]={3.106686069,3.106686069,4.660029103,4.136430327,4.136430327,4.136430327};
 for(size_t i=0;i<d.r.size();++i){double t=d.n(i,"t");if(t<lo||t>hi)continue;++N;auto p=prediction.p[i],e=ee.p[i],actual=truth.at(t);Eigen::Vector3d goal=actual+Eigen::Vector3d(0,-.11,0);predError.push_back((p-actual).norm());eeError.push_back((e-goal).norm());dt.push_back(d.n(i,"dt"));vsat+=d.n(i,"scale")<.999999;
  Eigen::Vector3d tv=(truth.at(t+.01)-truth.at(t-.01))/.02;
  velocityPrediction.push_back((Eigen::Vector3d(d.n(i,"vx"),d.n(i,"vy"),d.n(i,"vz"))-tv).norm());
  actualRelativeVelocity.push_back((Eigen::Vector3d(d.n(i,"ee_vx"),d.n(i,"ee_vy"),d.n(i,"ee_vz"))-tv).norm());
  KDL::JntArray q(6);bool acc=false,cl=false;double vr=0,rr=0;for(int j=0;j<6;++j){std::string k=std::to_string(j);q(j)=d.n(i,"ref"+k);acc|=std::abs(d.n(i,"raw"+k)*d.n(i,"scale")-d.n(i,"limited"+k))>.00001;cl|=std::abs(q(j)-d.n(i,"actual"+k))>=.1199;vr=std::max(vr,std::abs(d.n(i,"vel"+k))/vmax[j]);rr=std::max(rr,std::abs(d.n(i,"raw"+k))/vmax[j]);}
  asat+=acc;clip+=cl;velRatio.push_back(vr);rawRatios.push_back(rr);KDL::Frame frame;fk.JntToCart(q,frame);Eigen::Vector3d ref(frame.p.x(),frame.p.y(),frame.p.z());sr.t.push_back(t);sr.p.push_back(ref);servoError.push_back((ref-e).norm());
 }
 double previous=-1.;for(size_t i=0;i<c.r.size();++i){double t=c.n(i,"t");if(t<lo||t>hi)continue;controllerError.push_back((cr.p[i]-ca.p[i]).norm());qdError.push_back(c.n(i,"max_q_error"));if(previous>0)ctrPeriod.push_back(t-previous);previous=t;}
 previous=-1.;for(size_t i=0;i<cmd.r.size();++i){double t=cmd.n(i,"receive");if(t<lo||t>hi)continue;if(previous>0)cmdPeriod.push_back(t-previous);previous=t;}
 for(size_t i=0;i<vis.r.size();++i){double t=vis.n(i,"capture");if(t<lo||t>hi)continue;Eigen::Vector3d p(vis.n(i,"x"),vis.n(i,"y"),vis.n(i,"z"));visionError.push_back((p-truth.at(t)).norm());latency.push_back(vis.n(i,"receive")-t);uncompensated.push_back((p-truth.at(vis.n(i,"receive"))).norm());}
 metric("uncompensated_received_vision_rmse_mm",1000*rms(uncompensated));metric("predicted_velocity_error_rmse_mps",rms(velocityPrediction));metric("actual_relative_velocity_truth_rmse_mps",rms(actualRelativeVelocity));
 metric("samples",N);metric("vision_capture_rmse_mm",1000*rms(visionError));metric("prediction_current_rmse_mm",1000*rms(predError));metric("actual_true_standoff_error_rmse_mm",1000*rms(eeError));metric("integrated_reference_to_actual_rmse_mm",1000*rms(servoError));metric("controller_reference_to_actual_rmse_mm",1000*rms(controllerError));metric("controller_q_error_p95_rad",quantile(qdError,.95));metric("vision_latency_median_ms",1000*quantile(latency,.5));metric("tick_period_median_ms",1000*quantile(dt,.5));metric("tick_period_p95_ms",1000*quantile(dt,.95));metric("command_period_median_ms",1000*quantile(cmdPeriod,.5));metric("command_period_p95_ms",1000*quantile(cmdPeriod,.95));metric("controller_state_period_median_ms",1000*quantile(ctrPeriod,.5));metric("velocity_saturation_fraction",vsat/N);metric("acceleration_saturation_fraction",asat/N);metric("reference_clamp_fraction",clip/N);metric("actual_velocity_limit_ratio_peak",quantile(velRatio,1));metric("raw_velocity_limit_ratio_peak",quantile(rawRatios,1));
 auto base=harmonic(truth,lo,hi);for(auto pair:std::vector<std::pair<std::string,Series>>{{"truth",truth},{"prediction",prediction},{"servo_reference",sr},{"controller_reference",cr},{"actual",ee}}){auto f=harmonic(pair.second,lo,hi);double phase=std::remainder(base.second-f.second,2*3.141592653589793);metric(pair.first+"_x_amplitude_mm",1000*f.first);metric(pair.first+"_x_lag_vs_truth_ms",1000*phase/std::sqrt(9.81/.65));}
 Series truth_v,pred_v,actual_v;
 for(size_t i=0;i<d.r.size();++i){double t=d.n(i,"t");Eigen::Vector3d tv=(truth.at(t+.01)-truth.at(t-.01))/.02;
  truth_v.t.push_back(t);truth_v.p.push_back(tv);pred_v.t.push_back(t);pred_v.p.emplace_back(d.n(i,"vx"),d.n(i,"vy"),d.n(i,"vz"));actual_v.t.push_back(t);actual_v.p.emplace_back(d.n(i,"ee_vx"),d.n(i,"ee_vy"),d.n(i,"ee_vz"));}
 auto vb=harmonic(truth_v,lo,hi);
 for(auto pair:std::vector<std::pair<std::string,Series>>{{"truth_velocity",truth_v},{"estimated_velocity",pred_v},{"actual_velocity",actual_v}}){auto f=harmonic(pair.second,lo,hi);metric(pair.first+"_x_amplitude_mps",f.first);metric(pair.first+"_x_lag_ms",1000*std::remainder(vb.second-f.second,2*3.141592653589793)/std::sqrt(9.81/.65));}
}
