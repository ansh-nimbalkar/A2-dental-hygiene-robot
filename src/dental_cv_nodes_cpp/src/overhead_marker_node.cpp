#include "dental_cv_nodes_cpp/vision.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <std_msgs/msg/string.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <iomanip>
#include <sstream>

class OverheadNode final : public rclcpp::Node {
public:
  OverheadNode() : Node("overhead_marker_node") {
    const std::string topic = declare_parameter<std::string>("image_topic", "/overhead/image_raw");
    dict_ = declare_parameter<std::string>("aruco_dictionary", "DICT_5X5_50");
    report_pub_ = create_publisher<std_msgs::msg::String>("/dental/table_markers", 10);
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>("/dental/table_debug_image", rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::Image>(topic,rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {process(msg);});
    RCLCPP_INFO(get_logger(),"C++ overhead ArUco: %s, dictionary=%s (no robot commands)",topic.c_str(),dict_.c_str());
  }
private:
  void process(const sensor_msgs::msg::Image::ConstSharedPtr &msg) {
    try {
      cv::Mat img = cv_bridge::toCvShare(msg,sensor_msgs::image_encodings::BGR8)->image;
      auto marks = dental_cv::detect_aruco(img,dict_);
      cv::Mat H;
      const bool four = dental_cv::four_marker_homography(marks,H);
      std::ostringstream s; s << std::fixed << std::setprecision(6);
      s << "{\"source\":\"overhead\",\"camera_frame\":\"" << dental_cv::json_escape(msg->header.frame_id)
        << "\",\"stamp_sec\":" << msg->header.stamp.sec << ",\"stamp_nanosec\":" << msg->header.stamp.nanosec
        << ",\"mode\":\"aruco\",\"found\":" << marks.size() << ",\"all_four_found\":" << (four?"true":"false")
        << ",\"dictionary\":\"" << dental_cv::json_escape(dict_) << "\",\"markers\":[";
      for (size_t i=0;i<marks.size();++i) {if (i) s << ','; s << dental_cv::marker_json(marks[i]);}
      s << "],\"homography_pixel_to_table_unit\":";
      if (four) {
        s << '[';
        for (int r=0;r<3;++r) { if(r) s<<','; s<<'['; for(int c=0;c<3;++c) {if(c) s<<','; s<<H.at<double>(r,c);} s<<']';}
        s << ']';
      } else s << "null";
      s << ",\"units\":\"pixels; normalized plane only (NO metres)\","
           "\"note\":\"Decoded ArUco IDs; homography is unitless, not camera/robot calibration\"}";
      std_msgs::msg::String result; result.data=s.str(); report_pub_->publish(result);
      cv::Mat annotation=img.clone(); dental_cv::annotate_markers(annotation,marks);
      cv::putText(annotation,"ArUco detected: " + std::to_string(marks.size()),{15,32},
                  cv::FONT_HERSHEY_SIMPLEX,.8,{0,220,0},2);
      cv_bridge::CvImage debug(msg->header,sensor_msgs::image_encodings::BGR8,annotation);
      debug_pub_->publish(*debug.toImageMsg());
    } catch(const std::exception &e) {RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),5000,"Overhead processing: %s",e.what());}
  }
  std::string dict_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr report_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
};
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<OverheadNode>());
  rclcpp::shutdown();
  return 0;
}
