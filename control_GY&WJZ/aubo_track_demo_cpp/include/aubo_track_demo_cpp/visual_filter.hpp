#pragma once
#include <Eigen/Dense>
#include <cmath>

namespace aubo_demo {
inline Eigen::Matrix<double,6,1> dampedVelocity(
    const Eigen::Matrix<double,6,6>& J,const Eigen::Matrix<double,6,1>& twist,double damping=.05){
  Eigen::Matrix<double,6,6> normal=J*J.transpose();
  normal.diagonal().array()+=damping*damping;
  return J.transpose()*normal.ldlt().solve(twist);
}
// Capture-time constant-velocity KF; acceleration noise grows prediction uncertainty.
class VisualFilter {
public:
  using V3 = Eigen::Vector3d;
  using M3 = Eigen::Matrix3d;
  Eigen::Matrix<double, 6, 1> x = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 6> P = Eigen::Matrix<double, 6, 6>::Identity();
  double stamp = -1.;
  int frames = 0;
  double acceleration_noise = 0.8;
  void reset() { stamp = -1.; frames = 0; }
  void propagate(double dt, Eigen::Matrix<double,6,1> & state,
                 Eigen::Matrix<double,6,6> & covariance) const {
    Eigen::Matrix<double,6,6> F = Eigen::Matrix<double,6,6>::Identity();
    F.topRightCorner<3,3>() = M3::Identity()*dt;
    Eigen::Matrix<double,6,3> G;
    G.topRows<3>() = M3::Identity()*dt*dt*.5;
    G.bottomRows<3>() = M3::Identity()*dt;
    state = F*state;
    covariance = F*covariance*F.transpose()+G*G.transpose()*acceleration_noise*acceleration_noise;
  }
  bool update(double t, const V3 & z, const M3 & R) {
    if (!std::isfinite(t) || !z.allFinite() || !R.allFinite() ||
        (R-R.transpose()).norm()>1e-8 || Eigen::SelfAdjointEigenSolver<M3>(R).eigenvalues().minCoeff()<=0.) return false;
    if (stamp >= 0. && t <= stamp) return false;
    if (stamp < 0. || t-stamp>.25) {
      x.setZero(); x.head<3>()=z; P.setZero();
      P.topLeftCorner<3,3>()=R; P.bottomRightCorner<3,3>()=M3::Identity()*.04;
      stamp=t; frames=1; return true;
    }
    auto xp=x; auto pp=P; propagate(t-stamp,xp,pp);
    const V3 innovation=z-xp.head<3>();
    M3 S=pp.topLeftCorner<3,3>()+R;
    // Broad warm-up gate, then 3D chi-square innovation gate.
    if (innovation.dot(S.ldlt().solve(innovation))> (frames<6?100.:16.27)) return false;
    Eigen::Matrix<double,6,3> K=pp.leftCols<3>()*S.inverse();
    x=xp+K*innovation;
    Eigen::Matrix<double,6,6> A=Eigen::Matrix<double,6,6>::Identity();
    A.leftCols<3>()-=K;
    P=A*pp*A.transpose()+K*R*K.transpose(); // Joseph form
    stamp=t; ++frames; return true;
  }
  bool predict(double t, V3 & p, V3 & v, double & sigma) const {
    if(stamp<0. || t<stamp || t-stamp>.30) return false;
    auto xp=x; auto pp=P; propagate(t-stamp,xp,pp);
    p=xp.head<3>(); v=xp.tail<3>();
    sigma=std::sqrt(std::max(0.,Eigen::SelfAdjointEigenSolver<M3>(pp.topLeftCorner<3,3>()).eigenvalues().maxCoeff()));
    return p.allFinite() && v.allFinite() && std::isfinite(sigma);
  }
};
enum class Grade { Observe, Approach, Follow, Extend };
struct GradeSwitch {
  Grade state=Grade::Observe;
  int enter_count=0, exit_count=0;
  double entered=0.;
  void update(double t, bool locked, double d, double uncertainty,
              double r, double R, double r0, double delta1, double delta2,
              int confirm=2, double timeout=.8) {
    Grade previous=state;
    if(!locked) { state=Grade::Observe; enter_count=exit_count=0; }
    else if(state==Grade::Observe) state=Grade::Approach;
    else if(state==Grade::Approach) {
      enter_count=(d<=r && uncertainty<=delta1)?enter_count+1:0;
      if(enter_count>=confirm) state=Grade::Follow;
    } else if(state==Grade::Follow) {
      exit_count=(d>=R || uncertainty>delta2)?exit_count+1:0;
      if(exit_count>=confirm) state=Grade::Approach;
      else if(d<=r0 && uncertainty<=delta1) state=Grade::Extend;
    } else if(d>=2*r0 || uncertainty>delta2 || t-entered>=timeout) state=Grade::Follow;
    if(state!=previous) { entered=t; enter_count=exit_count=0; }
  }
};
}
