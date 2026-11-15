#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "dental_interfaces/msg/dental_finding_array.hpp"
#include "dental_interfaces/msg/dental_target.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"

// Turns one completed inspection into at most one treatment target.
// Every finding is checked, its point AND normal are transformed from the
// camera frame into the robot base frame with TF2, and the most confident
// finding that passes the geometry checks is published. The target keeps the
// inspection's acquisition stamp so the supervisor can match the two.
class TargetManagerNode : public rclcpp::Node {
 public:
  using Finding = dental_interfaces::msg::DentalFinding;
  using FindingArray = dental_interfaces::msg::DentalFindingArray;
  using DentalTarget = dental_interfaces::msg::DentalTarget;
  using Marker = visualization_msgs::msg::Marker;

  TargetManagerNode() : Node("target_manager") {
    base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_link");
    // TODO(david): tune on robot together with perception's
    // full_confidence_area_px; 0.75 needs a blob of about 300 px.
    confidence_threshold_ = declare_parameter<double>("min_confidence", 0.75);
    tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.2);

    // Box around the jaw in the base frame that the brush may be sent to.
    // It keeps targets off the table and away from the safety planes, and
    // stays inside the UR5e's comfortable reach with the tool attached.
    // TODO(david): set from the measured jaw placement in workcell.real.yaml.
    workspace_min_ = vector_parameter("workspace_min_m", {0.40, -0.15, 0.0});
    workspace_max_ = vector_parameter("workspace_max_m", {0.70, 0.15, 0.10});
    // The brush cannot reach surfaces facing the table. A normal with
    // z = 0 is a side face; the slightly negative default still allows those.
    // TODO(david): raise if side-face approaches prove unreliable.
    min_normal_z_ = declare_parameter<double>("min_normal_z", -0.2);

    // TF2 listener (Lab 2 listener pattern).
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    targets_pub_ = create_publisher<dental_interfaces::msg::DentalTarget>(
        "/dental/targets/selected", rclcpp::QoS(10));
    // Arrow along the approach direction so the choice can be checked in RViz.
    marker_pub_ = create_publisher<Marker>("/dental/targets/marker", rclcpp::QoS(10));

    findings_sub_ = create_subscription<dental_interfaces::msg::DentalFindingArray>(
        "/dental/perception/findings", rclcpp::QoS(10),
        [this](dental_interfaces::msg::DentalFindingArray::ConstSharedPtr msg) {
          on_findings(msg);
        });

    RCLCPP_INFO(get_logger(), "Target manager ready; targets in '%s'", base_frame_.c_str());
  }

 private:
  std::vector<double> vector_parameter(const std::string &name,
                                       const std::vector<double> &fallback) {
    const auto values = declare_parameter<std::vector<double>>(name, fallback);
    if (values.size() != 3) {
      throw std::invalid_argument(name + " must contain three values [x, y, z]");
    }
    return values;
  }

  static bool finite(const geometry_msgs::msg::Point &p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
  }

  // Checks that only need the finding as perception reported it.
  bool valid_measurement(const Finding &finding, std::string &why) const {
    if (finding.confidence < confidence_threshold_) {
      why = "confidence " + std::to_string(finding.confidence) + " below threshold";
      return false;
    }
    const auto &n = finding.surface_normal;
    const double length = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
    if (!finite(finding.position) || !std::isfinite(length) || std::abs(length - 1.0) > 0.05) {
      why = "position or normal not finite / not unit length";
      return false;
    }
    return true;
  }

  // Checks on the finding after it is expressed in the base frame.
  bool reachable(const Finding &finding, std::string &why) const {
    const auto &p = finding.position;
    const double xyz[3] = {p.x, p.y, p.z};
    for (int i = 0; i < 3; ++i) {
      if (xyz[i] < workspace_min_[i] || xyz[i] > workspace_max_[i]) {
        why = "outside the jaw workspace box";
        return false;
      }
    }
    if (finding.surface_normal.z < min_normal_z_) {
      why = "surface faces the table";
      return false;
    }
    return true;
  }

  void on_findings(const FindingArray::ConstSharedPtr &msg) {
    if (msg->findings.empty()) {
      RCLCPP_INFO(get_logger(), "Inspection reported no findings; no target");
      return;
    }

    // One transform per inspection: every finding shares the same
    // acquisition frame and stamp. The camera rides on the arm, so the
    // transform must be the one at capture time, not the latest.
    geometry_msgs::msg::TransformStamped camera_to_base;
    try {
      camera_to_base = tf_buffer_->lookupTransform(
          base_frame_, msg->header.frame_id, rclcpp::Time(msg->header.stamp),
          rclcpp::Duration::from_seconds(tf_timeout_s_));
    } catch (const tf2::TransformException &e) {
      RCLCPP_WARN(get_logger(), "No target: cannot transform '%s' to '%s': %s",
                  msg->header.frame_id.c_str(), base_frame_.c_str(), e.what());
      return;
    }

    bool have_best = false;
    Finding best;
    for (const auto &finding : msg->findings) {
      std::string why;
      if (!valid_measurement(finding, why)) {
        RCLCPP_INFO(get_logger(), "Finding %u rejected: %s", finding.id, why.c_str());
        continue;
      }

      // Points take the full transform; normals are directions, so only the
      // rotation applies (tf2 does this for Vector3Stamped).
      geometry_msgs::msg::PointStamped point_in, point_out;
      point_in.header = msg->header;
      point_in.point = finding.position;
      tf2::doTransform(point_in, point_out, camera_to_base);

      geometry_msgs::msg::Vector3Stamped normal_in, normal_out;
      normal_in.header = msg->header;
      normal_in.vector = finding.surface_normal;
      tf2::doTransform(normal_in, normal_out, camera_to_base);

      Finding in_base = finding;
      in_base.position = point_out.point;
      const auto &n = normal_out.vector;
      const double length = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
      in_base.surface_normal.x = n.x / length;
      in_base.surface_normal.y = n.y / length;
      in_base.surface_normal.z = n.z / length;

      if (!reachable(in_base, why)) {
        RCLCPP_INFO(get_logger(), "Finding %u rejected: %s", finding.id, why.c_str());
        continue;
      }
      if (!have_best || in_base.confidence > best.confidence) {
        best = in_base;
        have_best = true;
      }
    }

    if (!have_best) {
      RCLCPP_WARN(get_logger(), "No target: all %zu finding(s) rejected", msg->findings.size());
      return;
    }

    DentalTarget target;
    target.header.stamp = msg->header.stamp;
    target.header.frame_id = base_frame_;
    target.finding = best;
    targets_pub_->publish(target);
    publish_marker(target);

    RCLCPP_INFO(get_logger(), "Selected finding %u (%s) at [%.3f, %.3f, %.3f], confidence %.2f",
                best.id, best.tooth_id.empty() ? "tooth unknown" : best.tooth_id.c_str(),
                best.position.x, best.position.y, best.position.z, best.confidence);
  }

  // Arrow from 3 cm outside the surface to the target point.
  void publish_marker(const DentalTarget &target) {
    const auto &p = target.finding.position;
    const auto &n = target.finding.surface_normal;

    Marker marker;
    marker.header = target.header;
    marker.ns = "selected_target";
    marker.id = 0;
    marker.type = Marker::ARROW;
    marker.action = Marker::ADD;
    geometry_msgs::msg::Point start;
    start.x = p.x + 0.03 * n.x;
    start.y = p.y + 0.03 * n.y;
    start.z = p.z + 0.03 * n.z;
    marker.points = {start, p};
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.003;  // shaft diameter
    marker.scale.y = 0.006;  // head diameter
    marker.scale.z = 0.008;  // head length
    marker.color.r = 1.0f;
    marker.color.g = 0.2f;
    marker.color.b = 0.6f;
    marker.color.a = 1.0f;
    marker_pub_->publish(marker);
  }

  std::string base_frame_;
  double confidence_threshold_;
  double tf_timeout_s_;
  std::vector<double> workspace_min_;
  std::vector<double> workspace_max_;
  double min_normal_z_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<dental_interfaces::msg::DentalTarget>::SharedPtr targets_pub_;
  rclcpp::Publisher<Marker>::SharedPtr marker_pub_;
  rclcpp::Subscription<dental_interfaces::msg::DentalFindingArray>::SharedPtr findings_sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TargetManagerNode>());
  rclcpp::shutdown();
  return 0;
}
