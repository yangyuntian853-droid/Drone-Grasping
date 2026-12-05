// Actual rendered RGB + metric depth. No Gazebo entity pose or swing equation.
#include <deque>
#include <map>
#include <cv_bridge/cv_bridge.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include "aubo_track_demo_cpp/depth_fit.hpp"

class RgbdTarget:public rclcpp::Node {
public:
  RgbdTarget():Node("rgbd_target"){
    side_=declare_parameter<double>("target_side",.06);
    latency_=declare_parameter<double>("latency_ms",100.)/1000.;
    auto p=declare_parameter<std::vector<double>>("camera_position",{.20,-.60,.50});
    auto rpy=declare_parameter<std::vector<double>>("camera_rpy",{0.,0.,.994837674});
    if(p.size()!=3 || rpy.size()!=3 || side_<=0 || latency_<0 || latency_>.2)throw std::runtime_error("invalid camera parameters");
    origin_=Eigen::Vector3d(p[0],p[1],p[2]);
    Eigen::Matrix3d optical;optical<<0,0,1,-1,0,0,0,-1,0;
    rotation_=Eigen::AngleAxisd(rpy[2],Eigen::Vector3d::UnitZ())*
      Eigen::AngleAxisd(rpy[1],Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(rpy[0],Eigen::Vector3d::UnitX())*optical;
    pub_=create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/vision/target",10);
    status_=create_publisher<std_msgs::msg::String>("/vision/status",10);
    info_=create_subscription<sensor_msgs::msg::CameraInfo>("/grading_camera/camera_info",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m){calibration_=m;});
    rgb_=create_subscription<sensor_msgs::msg::Image>("/grading_camera/image",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::Image::ConstSharedPtr m){
      colors_[rclcpp::Time(m->header.stamp).nanoseconds()]=m;match();});
    depth_=create_subscription<sensor_msgs::msg::Image>("/grading_camera/depth_image",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::Image::ConstSharedPtr m){
      depths_[rclcpp::Time(m->header.stamp).nanoseconds()]=m;match();});
    timer_=create_wall_timer(std::chrono::milliseconds(5),[this]{
      double t=now().seconds();if(last_time_>t){pending_.clear();colors_.clear();depths_.clear();}last_time_=t;
      while(!pending_.empty() && t-rclcpp::Time(pending_.front().header.stamp).seconds()>=latency_){pub_->publish(pending_.front());pending_.pop_front();}
    });
  }
private:
  void status(const std::string&s){std_msgs::msg::String m;m.data=s;status_->publish(m);}
  void match(){
    while(colors_.size()>8)colors_.erase(colors_.begin());while(depths_.size()>8)depths_.erase(depths_.begin());
    for(auto it=colors_.begin();it!=colors_.end();){
      auto d=depths_.find(it->first);if(d==depths_.end()){++it;continue;}
      if(calibration_)process(it->second,d->second);
      depths_.erase(d);it=colors_.erase(it);
    }
  }
  void process(sensor_msgs::msg::Image::ConstSharedPtr rgb,sensor_msgs::msg::Image::ConstSharedPtr depth){
    if(depth->encoding!="32FC1" || rgb->width!=depth->width || rgb->height!=depth->height ||
       calibration_->width!=depth->width || calibration_->height!=depth->height){status("invalid_image_format");return;}
    try{
      auto color=cv_bridge::toCvCopy(rgb,"bgr8")->image;
      auto metric=cv_bridge::toCvCopy(depth,"32FC1")->image;
      cv::Mat hsv,mask1,mask2,mask;cv::cvtColor(color,hsv,cv::COLOR_BGR2HSV);
      cv::inRange(hsv,cv::Scalar(0,100,60),cv::Scalar(12,255,255),mask1);
      cv::inRange(hsv,cv::Scalar(168,100,60),cv::Scalar(180,255,255),mask2);mask=mask1|mask2;
      cv::Mat labels,stats,centroids;int n=cv::connectedComponentsWithStats(mask,labels,stats,centroids);
      double fx=calibration_->k[0],fy=calibration_->k[4],cx=calibration_->k[2],cy=calibration_->k[5];
      if(fx<=0 || fy<=0)return;
      std::vector<aubo_demo::DepthFit> candidates;
      for(int label=1;label<n;++label){
        if(stats.at<int>(label,cv::CC_STAT_AREA)<60)continue;
        int x=stats.at<int>(label,cv::CC_STAT_LEFT),y=stats.at<int>(label,cv::CC_STAT_TOP);
        int w=stats.at<int>(label,cv::CC_STAT_WIDTH),h=stats.at<int>(label,cv::CC_STAT_HEIGHT);
        if(x<=1 || y<=1 || x+w>=mask.cols-1 || y+h>=mask.rows-1)continue;
        std::vector<Eigen::Vector3d> cloud;
        for(int row=y+1;row<y+h-1;++row)for(int col=x+1;col<x+w-1;++col){
          if(labels.at<int>(row,col)!=label)continue;float z=metric.at<float>(row,col);
          if(!std::isfinite(z) || z<.08 || z>2.)continue;
          cloud.emplace_back((col-cx)*z/fx,(row-cy)*z/fy,z);
        }
        aubo_demo::DepthFit fit;if(aubo_demo::fitCube(cloud,side_,fit))candidates.push_back(fit);
      }
      if(candidates.size()!=1){status(candidates.empty()?"no_valid_face":"ambiguous_targets");return;}
      auto &fit=candidates[0];Eigen::Vector3d center=origin_+rotation_*fit.center;
      // Includes calibration/shape-model floor, not only standard error of mean.
      double variance=std::pow(std::max(.002,fit.rms),2);
      geometry_msgs::msg::PoseWithCovarianceStamped m;m.header=rgb->header;m.header.frame_id="base_link";
      m.pose.pose.position.x=center.x();m.pose.pose.position.y=center.y();m.pose.pose.position.z=center.z();
      Eigen::Quaterniond q(rotation_);m.pose.pose.orientation.x=q.x();m.pose.pose.orientation.y=q.y();
      m.pose.pose.orientation.z=q.z();m.pose.pose.orientation.w=q.w();
      for(int i=0;i<3;++i)m.pose.covariance[i*6+i]=variance;
      // Orientation is NOT a full cube orientation estimate. Mark it unknown;
      // controller currently uses calibrated approach/tool orientation.
      for(int i=3;i<6;++i)m.pose.covariance[i*6+i]=1e6;
      if(pending_.size()<30)pending_.push_back(m);status("rgbd_face_valid");
      RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),2000,"RGB-D center=(%.3f, %.3f, %.3f) inliers=%d rms=%.4f",center.x(),center.y(),center.z(),fit.count,fit.rms);
    }catch(const cv::Exception&e){status("opencv_error");RCLCPP_WARN(get_logger(),"%s",e.what());}
     catch(const cv_bridge::Exception&e){status("image_conversion_error");RCLCPP_WARN(get_logger(),"%s",e.what());}
  }
  Eigen::Vector3d origin_;Eigen::Matrix3d rotation_;double side_,latency_,last_time_=0;
  std::map<int64_t,sensor_msgs::msg::Image::ConstSharedPtr>colors_,depths_;
  std::deque<geometry_msgs::msg::PoseWithCovarianceStamped>pending_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr calibration_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_,depth_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<RgbdTarget>());rclcpp::shutdown();}
