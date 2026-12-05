#pragma once
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <random>

namespace aubo_demo {
struct DepthFit { Eigen::Vector3d center,normal; double rms; int count; };
// Fit the dominant visible cube face. Known side length is a shape prior, not
// simulator position. Reject clipped, non-planar and ambiguous candidates.
inline bool fitCube(const std::vector<Eigen::Vector3d>& points,double side,DepthFit& out){
  if(points.size()<50)return false;
  std::mt19937 rng(19);std::uniform_int_distribution<size_t> pick(0,points.size()-1);
  std::vector<Eigen::Vector3d> best;
  for(int k=0;k<80;++k){
    auto a=points[pick(rng)], b=points[pick(rng)], c=points[pick(rng)];
    Eigen::Vector3d normal=(b-a).cross(c-a);if(normal.norm()<1e-8)continue;normal.normalize();
    std::vector<Eigen::Vector3d> in;
    for(auto &p:points)if(std::abs(normal.dot(p-a))<.0025)in.push_back(p);
    if(in.size()>best.size())best=std::move(in);
  }
  if(best.size()<50 || best.size()<points.size()*.45)return false;
  Eigen::Vector3d mean=Eigen::Vector3d::Zero();for(auto&p:best)mean+=p;mean/=best.size();
  Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero();for(auto&p:best)covariance+=(p-mean)*(p-mean).transpose();covariance/=best.size();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
  Eigen::Vector3d normal=eig.eigenvectors().col(0),u=eig.eigenvectors().col(2),v=eig.eigenvectors().col(1);
  if(normal.dot(mean)>0)normal=-normal; // outward, towards optical origin
  if(std::abs(normal.dot(mean.normalized()))<.35)return false;
  std::vector<cv::Point2f> plane;
  // RANSAC only rejects normal residuals. Isolated points on the same plane
  // must not enlarge the metric rectangle (e.g. background depth leakage).
  for(auto&p:best){
    double x=(p-mean).dot(u),y=(p-mean).dot(v);
    if(std::hypot(x,y)<=side*.80)plane.emplace_back(x,y);
  }
  if(plane.size()<50)return false;
  auto rect=cv::minAreaRect(plane);
  if(rect.size.width<side*.75 || rect.size.height<side*.75 || rect.size.width>side*1.22 || rect.size.height>side*1.22)return false;
  out.rms=std::sqrt(std::max(0.,eig.eigenvalues()[0]));if(out.rms>.002)return false;
  out.center=mean+u*rect.center.x+v*rect.center.y-normal*(side*.5);
  out.normal=normal;out.count=best.size();return out.center.allFinite();
}
}
