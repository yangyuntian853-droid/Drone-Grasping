#include <gtest/gtest.h>
#include "aubo_track_demo_cpp/visual_filter.hpp"
#include "aubo_track_demo_cpp/depth_fit.hpp"
#include "aubo_track_demo_cpp/surface_tracker.hpp"
using namespace aubo_demo;
TEST(SurfaceTracker, MovingTargetSynchronizationAndNoAutomaticClosing){
  SurfaceTracker s;Eigen::Vector3d tool(0.,-.11,0.),face(0.,-.03,0.),v(.2,0.,0.),n(0.,-1.,0.);
  for(int i=0;i<12;++i)s.update(1./30,tool,Eigen::Vector3d::Zero(),face,v,n,1.,.002,true,false,.01);
  EXPECT_FALSE(s.ready); // momentary spatial proximity is insufficient
  for(int i=0;i<9;++i){auto u=s.update(1./30,tool,v,face,v,n,1.,.002,true,false,.01);
    EXPECT_NEAR(u.y(),0.,1e-9);}
  EXPECT_TRUE(s.ready);EXPECT_DOUBLE_EQ(s.gap_reference,.08);
  EXPECT_TRUE(s.speed_ready);
  s.update(1./30,tool,v,face,v,n,1.,.002,true,true,.01);
  EXPECT_LT(s.gap_reference,.08);
  s.update(1./30,tool,v,face,v,n,1.,.002,false,true,.01);EXPECT_FALSE(s.ready);
}
TEST(SurfaceTracker, VelocityGoalDoesNotAuthorizeClosingWithPositionError){
  SurfaceTracker s;Eigen::Vector3d v(.2,0.,0.);
  for(int i=0;i<12;++i)s.update(.033,{.04,-.11,0.},v,{0.,-.03,0.},v,{0.,-1.,0.},1.,.002,true,true,.01);
  EXPECT_TRUE(s.speed_ready);EXPECT_FALSE(s.ready);EXPECT_DOUBLE_EQ(s.gap_reference,.08);
}
TEST(SurfaceTracker, BrakingAndAlignmentGate){
  SurfaceTracker s;Eigen::Vector3d n(0.,-1.,0.),face(0.,-.03,0.),tool(0.,-.031,0.);
  auto u=s.update(.033,tool,{0.,.2,0.},face,Eigen::Vector3d::Zero(),n,1.,.002,true,true,.01);
  EXPECT_LE(u.y(),0.);EXPECT_FALSE(s.ready);
  for(int i=0;i<20;++i)s.update(.033,{0.,-.11,0.},Eigen::Vector3d::Zero(),face,Eigen::Vector3d::Zero(),n,0.,.002,true,false,.01);
  EXPECT_FALSE(s.ready);
}
TEST(VelocityFeedforward, SingularJacobianStaysBounded){
  Eigen::Matrix<double,6,6> J=Eigen::Matrix<double,6,6>::Zero();
  Eigen::Matrix<double,6,1> twist=Eigen::Matrix<double,6,1>::Ones();
  EXPECT_DOUBLE_EQ(dampedVelocity(J,twist).norm(),0.);
  J.diagonal()<<1.,1.,1.,1.,1.,1e-7;
  auto dq=dampedVelocity(J,twist);
  EXPECT_TRUE(dq.allFinite());EXPECT_LT(dq[5],.001);EXPECT_NEAR(dq[0],1.,.003);
}
TEST(VisualFilter, DelayPredictionOutliersAndStale){
  VisualFilter f;Eigen::Matrix3d R=Eigen::Matrix3d::Identity()*4e-6;
  for(int i=0;i<60;++i){double t=i/30.;ASSERT_TRUE(f.update(t,{.5+.08*t,.02,.5},R));}
  Eigen::Vector3d p,v;double sigma;
  ASSERT_TRUE(f.predict(f.stamp+.125,p,v,sigma));
  EXPECT_NEAR(p.x(),.5+.08*(f.stamp+.125),.003);EXPECT_NEAR(v.x(),.08,.01);
  double old=f.stamp;EXPECT_FALSE(f.update(old-.1,{.5,0,.5},R));
  EXPECT_FALSE(f.update(old+.033,{3.,2.,4.},R));EXPECT_DOUBLE_EQ(old,f.stamp);
  double before=sigma;ASSERT_TRUE(f.predict(old+.25,p,v,sigma));EXPECT_GT(sigma,before);
  EXPECT_FALSE(f.predict(old+.4,p,v,sigma));
  R(0,0)=-1;EXPECT_FALSE(f.update(old+.033,{.5,0,.5},R));
}
TEST(GradeSwitch, HysteresisConfirmationAndLoss){
  GradeSwitch s;auto step=[&](double t,bool lock,double d,double u){s.update(t,lock,d,u,.06,.11,.03,.0175,.035);};
  step(0,true,.2,.004);EXPECT_EQ(s.state,Grade::Approach);
  step(.1,true,.055,.004);EXPECT_EQ(s.state,Grade::Approach);
  step(.2,true,.055,.004);EXPECT_EQ(s.state,Grade::Follow);
  step(.3,true,.08,.004);EXPECT_EQ(s.state,Grade::Follow);
  step(.4,true,.08,.05);step(.5,true,.08,.05);EXPECT_EQ(s.state,Grade::Approach);
  step(.6,true,.05,.004);step(.7,true,.05,.004);step(.8,true,.025,.004);EXPECT_EQ(s.state,Grade::Extend);
  step(.9,false,.025,.004);EXPECT_EQ(s.state,Grade::Observe);
}
TEST(DepthFit, CubeFaceAndIncompleteFace){
  std::vector<Eigen::Vector3d> points;
  for(int i=0;i<=30;++i)for(int j=0;j<=30;++j)points.emplace_back(-.03+.002*i,-.03+.002*j,.70);
  DepthFit fit;ASSERT_TRUE(fitCube(points,.06,fit));
  EXPECT_NEAR(fit.center.z(),.73,.001);EXPECT_NEAR(fit.center.x(),0.,.001);
  points.clear();for(int i=0;i<=8;++i)for(int j=0;j<=30;++j)points.emplace_back(-.03+.002*i,-.03+.002*j,.70);
  EXPECT_FALSE(fitCube(points,.06,fit));
}
TEST(DepthFit, NoiseAndOutlierRejection){
  std::mt19937 random(7);std::normal_distribution<double> noise(0.,.0005);
  std::vector<Eigen::Vector3d> points;
  for(int i=0;i<=30;++i)for(int j=0;j<=30;++j)
    points.emplace_back(-.03+.002*i,-.03+.002*j,.70+noise(random));
  for(int i=0;i<120;++i)points.emplace_back(.10*std::sin(i),.10*std::cos(i),.60+.001*i);
  DepthFit fit;ASSERT_TRUE(fitCube(points,.06,fit));EXPECT_NEAR(fit.center.z(),.73,.002);
  EXPECT_LT(fit.rms,.001);
}
TEST(VisualFilter, CaptureTimeSwingWithDelay){
  VisualFilter filter;Eigen::Matrix3d R=Eigen::Matrix3d::Identity()*4e-6;
  Eigen::Vector3d p,v;double sigma;
  for(int i=0;i<120;++i){double t=i/30.;
    ASSERT_TRUE(filter.update(t,{.59+.056*std::sin(3.88*t),0.,.5},R));
  }
  ASSERT_TRUE(filter.predict(filter.stamp+.125,p,v,sigma));
  EXPECT_LT(2*sigma,.025);
  EXPECT_NEAR(p.x(),.59+.056*std::sin(3.88*(filter.stamp+.125)),.025);
}
