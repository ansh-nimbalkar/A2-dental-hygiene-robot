#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "dental_interfaces/msg/dental_finding_array.hpp"
#include "dental_interfaces/msg/dental_target.hpp"
#include "dental_interfaces/srv/select_target.hpp"
#include "rclcpp/rclcpp.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class TargetManagerNode : public rclcpp::Node {
public:
  using Findings = dental_interfaces::msg::DentalFindingArray;
  using Select = dental_interfaces::srv::SelectTarget;
  TargetManagerNode() : Node("target_manager") {
    base_ = declare_parameter<std::string>("robot_base_frame", "base_link");
    threshold_ = declare_parameter<double>("min_confidence", .75);
    max_age_ = declare_parameter<double>("maximum_finding_age_s", 2.5);
    tooth_ids_ = declare_parameter<std::vector<std::string>>(
        "tooth_ids",
        {"tooth_01", "tooth_02", "tooth_03", "tooth_04", "tooth_05", "tooth_06",
         "tooth_07", "tooth_08", "tooth_09", "tooth_10"});
    if (threshold_ < 0 || threshold_ > 1 || max_age_ <= 0)
      throw std::runtime_error("Invalid target validation settings");
    buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ =
        std::make_unique<tf2_ros::TransformListener>(*buffer_, this, true);
    publisher_ = create_publisher<dental_interfaces::msg::DentalTarget>(
        "/dental/targets/selected", 10);
    subscription_ = create_subscription<Findings>(
        "/dental/perception/findings", 10, [this](Findings::ConstSharedPtr f) {
          try {
            auto result = select(*f, {});
            if (result.has_target)
              publisher_->publish(result.target);
          } catch (const std::exception &e) {
            RCLCPP_WARN(get_logger(), "Target selection: %s", e.what());
          }
        });
    service_ = create_service<Select>(
        "/dental/targets/select",
        [this](const Select::Request::SharedPtr request,
               Select::Response::SharedPtr response) {
          try {
            *response = select(request->findings, request->excluded_tooth_ids);
            if (response->has_target)
              publisher_->publish(response->target);
          } catch (const std::exception &e) {
            response->success = false;
            response->message = e.what();
          }
        });
    RCLCPP_INFO(get_logger(), "Target manager ready: timestamped point/normal "
                              "transforms and tooth-surface validation");
  }

private:
  Select::Response select(const Findings &findings,
                          const std::vector<std::string> &excluded) {
    Select::Response response;
    const double age = (now() - rclcpp::Time(findings.header.stamp)).seconds();
    if (findings.header.frame_id.empty() ||
        rclcpp::Time(findings.header.stamp).nanoseconds() == 0 || age < -.1 ||
        age > max_age_)
      throw std::runtime_error(
          "Findings are stale or have no acquisition frame/time");
    if (findings.findings.empty()) {
      response.success = true;
      response.message = "Completed inspection has no findings";
      return response;
    }
    const std::set<std::string> skip(excluded.begin(), excluded.end());
    std::vector<dental_interfaces::msg::DentalFinding> candidates;
    bool unexcluded = false;
    for (const auto &finding : findings.findings) {
      if (skip.count(finding.tooth_id))
        continue;
      unexcluded = true;
      const auto &p = finding.position;
      const auto &n = finding.surface_normal;
      const double values[] = {
          p.x, p.y, p.z, n.x, n.y, n.z, finding.confidence};
      if (std::any_of(std::begin(values), std::end(values),
                      [](double v) { return !std::isfinite(v); }))
        continue;
      if (finding.confidence < threshold_ || finding.confidence > 1 ||
          std::find(tooth_ids_.begin(), tooth_ids_.end(), finding.tooth_id) ==
              tooth_ids_.end())
        continue;
      if (std::abs(n.x * n.x + n.y * n.y + n.z * n.z - 1) > .01)
        continue;
      const auto t =
          buffer_->lookupTransform(finding.tooth_id, findings.header.frame_id,
                                   rclcpp::Time(findings.header.stamp),
                                   rclcpp::Duration::from_seconds(.25));
      tf2::Transform tooth_from_camera;
      tf2::fromMsg(t.transform, tooth_from_camera);
      const auto point = tooth_from_camera * tf2::Vector3(p.x, p.y, p.z);
      const auto normal =
          tooth_from_camera.getBasis() * tf2::Vector3(n.x, n.y, n.z);
      if (std::abs(point.x()) > .0035 || std::abs(point.y()) > .0035 ||
          std::abs(point.z()) > .005 || normal.z() < .9)
        continue;
      candidates.push_back(finding);
    }
    if (candidates.empty()) {
      response.success = !unexcluded;
      response.message =
          unexcluded ? "No finding passed confidence/tooth geometry validation"
                     : "All remaining teeth reached their attempt limit";
      return response;
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const auto &a, const auto &b) {
                if (a.confidence != b.confidence)
                  return a.confidence > b.confidence;
                if (a.tooth_id != b.tooth_id)
                  return a.tooth_id < b.tooth_id;
                return a.id < b.id;
              });
    const auto transform = buffer_->lookupTransform(
        base_, findings.header.frame_id, rclcpp::Time(findings.header.stamp),
        rclcpp::Duration::from_seconds(.25));
    tf2::Transform base_from_camera;
    tf2::fromMsg(transform.transform, base_from_camera);
    auto selected = candidates.front();
    const auto point = base_from_camera * tf2::Vector3(selected.position.x,
                                                       selected.position.y,
                                                       selected.position.z);
    const auto normal =
        base_from_camera.getBasis() * tf2::Vector3(selected.surface_normal.x,
                                                   selected.surface_normal.y,
                                                   selected.surface_normal.z);
    selected.position.x = point.x();
    selected.position.y = point.y();
    selected.position.z = point.z();
    selected.surface_normal.x = normal.x();
    selected.surface_normal.y = normal.y();
    selected.surface_normal.z = normal.z();
    response.target.header = findings.header;
    response.target.header.frame_id = base_;
    response.target.finding = selected;
    response.success = true;
    response.has_target = true;
    response.message = "Selected measured blemish on " + selected.tooth_id;
    return response;
  }
  std::string base_;
  double threshold_, max_age_;
  std::vector<std::string> tooth_ids_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<dental_interfaces::msg::DentalTarget>::SharedPtr publisher_;
  rclcpp::Subscription<Findings>::SharedPtr subscription_;
  rclcpp::Service<Select>::SharedPtr service_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<TargetManagerNode>());
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("target_manager"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
