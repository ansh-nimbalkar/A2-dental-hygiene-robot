#include "dental_cv_nodes_cpp/vision.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <std_msgs/msg/string.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/core.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

class RGBDBlemishNode final : public rclcpp::Node {
  using Image = sensor_msgs::msg::Image;
  using CameraInfo = sensor_msgs::msg::CameraInfo;
public:
  RGBDBlemishNode():Node("rgbd_blemish_node") {
    rgb_topic_ = declare_parameter<std::string>("rgb_topic", "/camera/camera/color/image_raw");
    depth_topic_ = declare_parameter<std::string>("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw");
    info_topic_ = declare_parameter<std::string>("camera_info_topic", "/camera/camera/color/camera_info");
    dict_ = declare_parameter<std::string>("aruco_dictionary", "DICT_5X5_50");
    roi_mode_ = declare_parameter<std::string>("roi_mode", "aruco_board_or_manual");
    roi_manual_ = declare_parameter<std::vector<double>>("roi_xywh_norm", {0.41,0.37,0.15,0.28});
    roi_board_ = declare_parameter<std::vector<double>>("board_roi_unit_xyxy", {0.25,0.28,0.75,0.72});
    dark_threshold_ = declare_parameter<int>("dark_threshold", 85);
    min_area_ = declare_parameter<int>("min_area_px", 25);
    max_area_ = declare_parameter<int>("max_area_px", 10000);
    sync_delta_ = declare_parameter<double>("sync_max_delta_sec", 0.035);
    min_depth_ = declare_parameter<double>("min_depth_m", 0.10);
    max_depth_ = declare_parameter<double>("max_depth_m", 3.0);
    report_pub_ = create_publisher<std_msgs::msg::String>("/dental/blemishes", 10);
    debug_pub_ = create_publisher<Image>("/dental/blemish_debug_image", rclcpp::SensorDataQoS());
    const auto qos=rclcpp::SensorDataQoS();
    rgb_sub_=create_subscription<Image>(rgb_topic_,qos,[this](Image::ConstSharedPtr msg){
      rgbs_.push_back(msg); if(rgbs_.size()>20) rgbs_.pop_front(); try_match();
    });
    depth_sub_=create_subscription<Image>(depth_topic_,qos,[this](Image::ConstSharedPtr msg){
      depths_.push_back(msg); if(depths_.size()>20) depths_.pop_front(); try_match();
    });
    info_sub_=create_subscription<CameraInfo>(info_topic_,qos,[this](CameraInfo::ConstSharedPtr msg){info_=msg;});
    RCLCPP_INFO(get_logger(),"C++ RGB-D: rgb=%s aligned_depth=%s info=%s. Optical frame only; NO robot motion.",
                rgb_topic_.c_str(),depth_topic_.c_str(),info_topic_.c_str());
  }
private:
  static int64_t stamp_ns(const Image &msg) {
    return static_cast<int64_t>(msg.header.stamp.sec)*1000000000LL + msg.header.stamp.nanosec;
  }
  void try_match() {
    if (rgbs_.empty() || depths_.empty()) return;
    Image::ConstSharedPtr rgb;
    for (auto it=rgbs_.rbegin();it!=rgbs_.rend();++it) {
      if (stamp_ns(**it)!=last_rgb_stamp_) {rgb=*it;break;}
    }
    if(!rgb) return;
    Image::ConstSharedPtr closest;
    int64_t best=std::numeric_limits<int64_t>::max();
    for (const auto &depth:depths_) {
      int64_t diff=std::llabs(stamp_ns(*rgb)-stamp_ns(*depth));
      if(diff<best) {best=diff;closest=depth;}
    }
    double delta=static_cast<double>(best)*1e-9;
    if(!closest || delta>sync_delta_) return;
    last_rgb_stamp_=stamp_ns(*rgb);
    try {process(rgb,closest,delta);}
    catch(const std::exception &e) {RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),5000,"RGB-D processing: %s",e.what());}
  }
  bool xyz_at(const cv::Mat &depth,int u,int v, const std::string &encoding,
              const CameraInfo &camera,cv::Vec3d &xyz) const {
    if (u<0||v<0||u>=depth.cols||v>=depth.rows) return false;
    if ((encoding!="16UC1" && encoding!="32FC1") || camera.k[0]<=0 || camera.k[4]<=0) return false;
    std::vector<double> depths;
    for(int y=std::max(0,v-3);y<std::min(depth.rows,v+4);++y) {
      for(int x=std::max(0,u-3);x<std::min(depth.cols,u+4);++x) {
        double z=encoding=="16UC1" ? depth.at<uint16_t>(y,x)*0.001 : depth.at<float>(y,x);
        if(std::isfinite(z)&&z>=min_depth_&&z<=max_depth_) depths.push_back(z);
      }
    }
    if(depths.empty()) return false;
    size_t middle=depths.size()/2;
    std::nth_element(depths.begin(),depths.begin()+middle,depths.end());
    const double z=depths[middle];
    xyz={ (u-camera.k[2])*z/camera.k[0], (v-camera.k[5])*z/camera.k[4], z};
    return true;
  }
  void process(const Image::ConstSharedPtr &rgb,const Image::ConstSharedPtr &depth,double delta) {
    cv::Mat bgr=cv_bridge::toCvShare(rgb,sensor_msgs::image_encodings::BGR8)->image;
    cv::Mat aligned=cv_bridge::toCvShare(depth)->image;
    if(bgr.size()!=aligned.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"RGB/depth sizes disagree. Driver must align depth to color.");
      return;
    }
    const bool supported_depth = (depth->encoding=="16UC1" && aligned.type()==CV_16UC1) ||
                                 (depth->encoding=="32FC1" && aligned.type()==CV_32FC1);
    if(!supported_depth) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Unsupported depth encoding: %s",depth->encoding.c_str());
      return;
    }
    const bool valid_info = info_ && info_->width==rgb->width && info_->height==rgb->height &&
                            info_->k[0]>0 && info_->k[4]>0;
    std::vector<dental_cv::Marker> marks;
    std::vector<cv::Point2f> tooth_quad;
    if(roi_mode_!="manual") {
      marks=dental_cv::detect_aruco(bgr,dict_);
      dental_cv::board_tooth_quad(marks,roi_board_,tooth_quad);
    }
    cv::Mat mask(bgr.rows,bgr.cols,CV_8UC1,cv::Scalar(0));
    const bool board_roi = !tooth_quad.empty();
    cv::Rect manual;
    if(board_roi) {
      std::vector<cv::Point> poly;
      for(auto p:tooth_quad) poly.emplace_back(cvRound(p.x),cvRound(p.y));
      cv::fillConvexPoly(mask,poly,cv::Scalar(255));
    } else {
      manual=dental_cv::manual_roi(bgr.size(),roi_manual_);
      cv::rectangle(mask,manual,cv::Scalar(255),cv::FILLED);
    }
    auto spots=dental_cv::detect_blemishes(bgr,mask,dark_threshold_,min_area_,max_area_);
    for(auto &spot:spots) {
      if(valid_info) {
        cv::Vec3d xyz;
        if(xyz_at(aligned,spot.center.x,spot.center.y,depth->encoding,*info_,xyz)) {
          spot.xyz_m=xyz; spot.has_xyz=true;
        }
      }
    }
    // Preserve Python-package JSON keys for team integration.
    std::ostringstream out;out<<std::fixed<<std::setprecision(6);
    out<<"{\"source\":\"rgbd\",\"stamp_sec\":"<<rgb->header.stamp.sec
       <<",\"stamp_nanosec\":"<<rgb->header.stamp.nanosec
       <<",\"frame_id\":\""<<dental_cv::json_escape(rgb->header.frame_id)<<"\""
       <<",\"rgb_depth_delta_sec\":"<<delta
       <<",\"calibrated_intrinsics\":"<<(valid_info?"true":"false")
       <<",\"type\":\"dark_blemish_on_model\",\"roi_source\":\""<<(board_roi?"aruco_board":"manual_roi")
       <<"\",\"marker_ids_seen\":[";
    for(size_t i=0;i<marks.size();++i){if(i)out<<',';out<<marks[i].id;}
    out<<"],\"detections\":[";
    for(size_t i=0;i<spots.size();++i) {
      if(i)out<<',';
      const auto &b=spots[i];
      out<<"{\"label\":\"dark_blemish\",\"center_px\":["<<b.center.x<<','<<b.center.y
         <<"],\"area_px\":"<<b.area<<",\"box_xywh\":["<<b.box.x<<','<<b.box.y<<','<<b.box.width<<','<<b.box.height
         <<"],\"point_camera_m\":";
      if (b.has_xyz) out<<"{\"x\":"<<b.xyz_m[0]<<",\"y\":"<<b.xyz_m[1]<<",\"z\":"<<b.xyz_m[2]<<'}';
      else out<<"null";
      out<<'}';
    }
    out<<"],\"note\":\"3D points are in COLOR CAMERA optical frame; no base_link robot poses or motion commands\"}";
    std_msgs::msg::String report;report.data=out.str();report_pub_->publish(report);

    cv::Mat debug=bgr.clone();
    if(board_roi) {
      std::vector<cv::Point> poly;
      for(auto p:tooth_quad) poly.emplace_back(cvRound(p.x),cvRound(p.y));
      cv::polylines(debug,poly,true,cv::Scalar(255,155,0),2);
    } else cv::rectangle(debug,manual,cv::Scalar(255,155,0),2);
    dental_cv::annotate_blemishes(debug,spots);
    cv::putText(debug,board_roi?"ROI: 4-marker board":"ROI: manually configured",{15,28},
                cv::FONT_HERSHEY_SIMPLEX,.65,cv::Scalar(255,155,0),2);
    cv_bridge::CvImage dbg(rgb->header,sensor_msgs::image_encodings::BGR8,debug);
    debug_pub_->publish(*dbg.toImageMsg());
  }
  std::string rgb_topic_,depth_topic_,info_topic_,dict_,roi_mode_;
  std::vector<double> roi_manual_,roi_board_;
  int dark_threshold_,min_area_,max_area_;
  double sync_delta_,min_depth_,max_depth_;
  int64_t last_rgb_stamp_=std::numeric_limits<int64_t>::min();
  std::deque<Image::ConstSharedPtr> rgbs_,depths_;
  CameraInfo::ConstSharedPtr info_;
  rclcpp::Subscription<Image>::SharedPtr rgb_sub_,depth_sub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr report_pub_;
  rclcpp::Publisher<Image>::SharedPtr debug_pub_;
};
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<RGBDBlemishNode>());
  rclcpp::shutdown();
  return 0;
}
