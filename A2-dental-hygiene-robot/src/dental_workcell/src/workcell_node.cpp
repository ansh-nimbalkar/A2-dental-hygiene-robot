#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <unordered_set>

#include <utility>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include <Eigen/Core>
#include <boost/variant/get.hpp>
#include <geometric_shapes/shape_operations.h>
#include "shape_msgs/msg/mesh.hpp"

#include "geometry_msgs/msg/pose.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp/rclcpp.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"

using namespace std::chrono_literals;

class WorkcellNode : public rclcpp::Node {
 public:
  using GetScene = moveit_msgs::srv::GetPlanningScene;
  using ApplyScene = moveit_msgs::srv::ApplyPlanningScene;

  WorkcellNode()
      : Node(
            "dental_workcell",
            rclcpp::NodeOptions()
                .automatically_declare_parameters_from_overrides(true)) {}

  
  void apply_workcell() {
    const auto profile = get_parameter("profile").as_string();
    const auto calibrated = get_parameter("calibrated").as_bool();
    const auto frame = get_parameter("reference_frame").as_string();

    const auto mode = get_parameter_or<std::string>("robot_mode", "fake");
    if (!((mode == "fake" && profile == "simulation" && !calibrated) ||
          (mode == "real" && profile == "real" && calibrated))) {
      throw std::runtime_error(
          "Workcell profile/calibration must match robot_mode: " + mode);
    }

    if (frame.empty()) {
      throw std::runtime_error("Workcell reference_frame is empty");
    }

    const auto object_ids =
        get_parameter("object_ids").as_string_array();

    if (object_ids.empty()) {
      throw std::runtime_error("Workcell object registry is empty");
    }

    std::unordered_set<std::string> seen_ids;

    std::vector<moveit_msgs::msg::CollisionObject> changes;
    std::vector<std::string> enabled_ids;
    std::vector<std::string> disabled_ids;

    // TF frames associated with enabled workcell objects.
    std::vector<geometry_msgs::msg::TransformStamped> configured_transforms;
    std::unordered_set<std::string> seen_tf_frames;

    // First validate and construct the enabled geometry.
    // No scene changes occur during this stage.
    for (const auto &id : object_ids) {
      if (id.empty() || !seen_ids.insert(id).second) {
        throw std::runtime_error(
            "Empty or duplicate workcell object ID: " + id);
      }

      const std::string prefix = "objects." + id + ".";
      const bool enabled =
          get_parameter(prefix + "enabled").as_bool();

      if (!enabled) {
        disabled_ids.push_back(id);
        continue;
      }

      const auto type =
          get_parameter(prefix + "geometry_type").as_string();

      if (type == "box") {
        changes.push_back(create_box(id, prefix, frame));
      } else if (type == "mesh") {
        changes.push_back(create_mesh(id, prefix, frame));
      } else {
        throw std::runtime_error(
            "Unsupported geometry type for object: " + id);
      }

      enabled_ids.push_back(id);

      // An object may optionally publish a corresponding TF frame.
      // Both the collision geometry and TF use the same YAML pose.
      const auto child_frame =
          get_parameter_or<std::string>(prefix + "tf_frame", "");
      const auto frame_ids = get_parameter_or<std::vector<std::string>>(
          prefix + "frame_ids", std::vector<std::string>{});

      if (child_frame.empty() && !frame_ids.empty()) {
        throw std::runtime_error("Child frames require an object tf_frame: " + id);
      }

      if (!child_frame.empty()) {
        // Avoid cycles and duplicate child-frame ownership.
        if (child_frame == frame ||
            !seen_tf_frames.insert(child_frame).second) {
          throw std::runtime_error(
              "Invalid or duplicate workcell TF frame: " + child_frame);
        }

        const auto pose = read_pose(prefix, id);

        geometry_msgs::msg::TransformStamped transform;
        transform.header.frame_id = frame;
        transform.child_frame_id = child_frame;

        transform.transform.translation.x = pose.position.x;
        transform.transform.translation.y = pose.position.y;
        transform.transform.translation.z = pose.position.z;

        transform.transform.rotation = pose.orientation;

        configured_transforms.push_back(transform);

        // Landmarks are relative to the object's CAD frame, so they follow
        // its configured placement without duplicating world coordinates.
        for (const auto &landmark : frame_ids) {
          if (landmark.empty() || landmark == frame ||
              !seen_tf_frames.insert(landmark).second) {
            throw std::runtime_error(
                "Invalid or duplicate workcell TF frame: " + landmark);
          }
          const auto landmark_pose =
              read_pose(prefix + "frames." + landmark + ".", landmark);
          geometry_msgs::msg::TransformStamped landmark_transform;
          landmark_transform.header.frame_id = child_frame;
          landmark_transform.child_frame_id = landmark;
          landmark_transform.transform.translation.x = landmark_pose.position.x;
          landmark_transform.transform.translation.y = landmark_pose.position.y;
          landmark_transform.transform.translation.z = landmark_pose.position.z;
          landmark_transform.transform.rotation = landmark_pose.orientation;
          configured_transforms.push_back(landmark_transform);
        }
      }
    }

    if (mode == "real") {
      for (const auto &required : {"tabletop", "jaw_model", "tool_rack",
                                    "rear_safety_plane", "right_safety_plane"}) {
        if (std::find(enabled_ids.begin(), enabled_ids.end(), required) == enabled_ids.end()) {
          throw std::runtime_error(std::string("Required real workcell object disabled/missing: ") + required);
        }
      }
    }

    // Keep scene RPCs on this node and bound every reply wait. A lost
    // startup response must not leave the workcell silently blocked forever.
    auto get_scene = create_client<GetScene>("/get_planning_scene");
    auto apply_scene = create_client<ApplyScene>("/apply_planning_scene");
    RCLCPP_INFO(get_logger(), "Waiting for MoveIt planning scene services");
    if (!get_scene->wait_for_service(10s) ||
        !apply_scene->wait_for_service(10s)) {
      throw std::runtime_error(
          "MoveIt planning scene services are unavailable");
    }

    // Query the current scene before constructing removals.
    // Only IDs are required here; avoid transferring full mesh geometry.
    RCLCPP_INFO(get_logger(), "Reading existing collision object IDs");
    const auto existing = registered_ids(get_scene);

    for (const auto &id : disabled_ids) {
      if (existing.find(id) == existing.end()) {
        RCLCPP_INFO(
            get_logger(), "Disabled object already absent: %s",
            id.c_str());
        continue;
      }

      moveit_msgs::msg::CollisionObject removal;
      removal.id = id;
      removal.header.frame_id = frame;
      removal.operation =
          moveit_msgs::msg::CollisionObject::REMOVE;

      changes.push_back(removal);

      RCLCPP_INFO(
          get_logger(), "Removing disabled object: %s",
          id.c_str());
    }

    // Apply additions, replacements and removals in one request.
    if (!changes.empty()) {
      auto request = std::make_shared<ApplyScene::Request>();
      request->scene.is_diff = true;
      request->scene.robot_state.is_diff = true;
      request->scene.world.collision_objects = changes;
      RCLCPP_INFO(get_logger(), "Applying %zu workcell object change(s)", changes.size());
      if (!request_scene<ApplyScene>(apply_scene, request, "ApplyPlanningScene")->success) {
        throw std::runtime_error("MoveIt rejected the workcell collision objects");
      }
    }

    // Verify the resulting planning scene.
    RCLCPP_INFO(get_logger(), "Verifying workcell collision object IDs");
    const auto registered = registered_ids(get_scene);

    for (const auto &id : enabled_ids) {
      if (registered.find(id) == registered.end()) {
        throw std::runtime_error(
            "Enabled object missing from MoveIt: " + id);
      }

      RCLCPP_INFO(
          get_logger(), "Verified collision object: %s",
          id.c_str());
    }

    for (const auto &id : disabled_ids) {
      if (registered.find(id) != registered.end()) {
        throw std::runtime_error(
            "Disabled object still present in MoveIt: " + id);
      }

      RCLCPP_INFO(
          get_logger(), "Verified object absent: %s",
          id.c_str());
    }

    // Publish workcell frames only after the collision scene
    // has been successfully synchronised and verified.
    workcell_transforms_ = std::move(configured_transforms);

    if (!workcell_transforms_.empty()) {
      tf_broadcaster_ =
          std::make_unique<tf2_ros::TransformBroadcaster>(this);

      // Publish at 10 Hz while this configuration is active.
      tf_timer_ = create_wall_timer(100ms, [this]() {
        const auto stamp = now();

        for (auto &transform : workcell_transforms_) {
          transform.header.stamp = stamp;
        }

        tf_broadcaster_->sendTransform(workcell_transforms_);
      });

      RCLCPP_INFO(
          get_logger(),
          "Publishing %zu configurable workcell TF frame(s)",
          workcell_transforms_.size());
    }

    RCLCPP_INFO(
        get_logger(),
        "Workcell synchronised: %zu enabled, %zu disabled, frame=%s",
        enabled_ids.size(),
        disabled_ids.size(),
        frame.c_str());
  }

 private:
  template <typename Service>
  typename Service::Response::SharedPtr request_scene(
      const typename rclcpp::Client<Service>::SharedPtr &client,
      const typename Service::Request::SharedPtr &request,
      const std::string &operation) {
    constexpr int attempts = 3;
    for (int attempt = 1; attempt <= attempts && rclcpp::ok(); ++attempt) {
      auto future = client->async_send_request(request);
      const auto status = rclcpp::spin_until_future_complete(
          shared_from_this(), future, 5s);
      if (status == rclcpp::FutureReturnCode::SUCCESS) {
        const auto response = future.get();
        if (!response) {
          throw std::runtime_error(operation + " returned no response");
        }
        return response;
      }
      client->remove_pending_request(future);
      if (status == rclcpp::FutureReturnCode::INTERRUPTED) {
        throw std::runtime_error(operation + " interrupted");
      }
      RCLCPP_WARN(
          get_logger(), "%s reply timed out (attempt %d/%d)",
          operation.c_str(), attempt, attempts);
    }
    throw std::runtime_error(operation + " failed after bounded retries");
  }

  std::unordered_set<std::string> registered_ids(
      const rclcpp::Client<GetScene>::SharedPtr &client) {
    auto request = std::make_shared<GetScene::Request>();
    request->components.components = request->components.WORLD_OBJECT_NAMES;
    const auto response = request_scene<GetScene>(
        client, request, "GetPlanningScene");
    std::unordered_set<std::string> ids;
    for (const auto &object : response->scene.world.collision_objects) {
      ids.insert(object.id);
    }
    return ids;
  }

  std::vector<double> read_array(
      const std::string &name,
      const std::size_t expected_size) {
    const auto values = get_parameter(name).as_double_array();

    if (values.size() != expected_size) {
      throw std::runtime_error(
          "Incorrect array size for parameter: " + name);
    }

    for (const double value : values) {
      if (!std::isfinite(value)) {
        throw std::runtime_error(
            "Non-finite value in parameter: " + name);
      }
    }

    return values;
  }

  geometry_msgs::msg::Pose read_pose(
      const std::string &prefix,
      const std::string &id) {

    const auto position =
        read_array(prefix + "position_m", 3);

    const auto orientation =
        read_array(prefix + "orientation_xyzw", 4);

    const double norm_squared =
        orientation[0] * orientation[0] +
        orientation[1] * orientation[1] +
        orientation[2] * orientation[2] +
        orientation[3] * orientation[3];

    if (std::abs(norm_squared - 1.0) > 0.01) {
      throw std::runtime_error(
          "Invalid orientation quaternion for: " + id);
    }

    geometry_msgs::msg::Pose pose;

    pose.position.x = position[0];
    pose.position.y = position[1];
    pose.position.z = position[2];

    pose.orientation.x = orientation[0];
    pose.orientation.y = orientation[1];
    pose.orientation.z = orientation[2];
    pose.orientation.w = orientation[3];

    return pose;
  }

  moveit_msgs::msg::CollisionObject create_box(
      const std::string &id,
      const std::string &prefix,
      const std::string &frame) {

    const auto dimensions =
        read_array(prefix + "dimensions_m", 3);

    for (const double dimension : dimensions) {
      if (dimension <= 0.0) {
        throw std::runtime_error(
            "Invalid box dimensions for: " + id);
      }
    }

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive.dimensions = {
        dimensions[0],
        dimensions[1],
        dimensions[2]
    };

    moveit_msgs::msg::CollisionObject object;
    object.id = id;
    object.header.frame_id = frame;
    object.pose.orientation.w = 1.0;

    object.primitives.push_back(primitive);
    object.primitive_poses.push_back(read_pose(prefix, id));

    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    RCLCPP_INFO(
        get_logger(),
        "Configured box '%s': %.3f x %.3f x %.3f m",
        id.c_str(),
        dimensions[0],
        dimensions[1],
        dimensions[2]);

    return object;
  }

  moveit_msgs::msg::CollisionObject create_mesh(
      const std::string &id,
      const std::string &prefix,
      const std::string &frame) {

    const auto resource =
        get_parameter(prefix + "mesh_resource").as_string();

    if (resource.empty()) {
      throw std::runtime_error(
          "Empty mesh resource for object: " + id);
    }

    const auto scale =
        read_array(prefix + "mesh_scale", 3);

    for (const double value : scale) {
      if (value <= 0.0) {
        throw std::runtime_error(
            "Invalid mesh scale for object: " + id);
      }
    }

    // Load STL geometry and apply the configured scale.
    const Eigen::Vector3d mesh_scale(
        scale[0], scale[1], scale[2]);

    std::unique_ptr<shapes::Mesh> mesh(
        shapes::createMeshFromResource(resource, mesh_scale));

    if (!mesh) {
      throw std::runtime_error(
          "Unable to load mesh: " + resource);
    }

    // Convert geometric_shapes mesh into a ROS message.
    shapes::ShapeMsg shape_message;

    if (!shapes::constructMsgFromShape(
            mesh.get(), shape_message)) {
      throw std::runtime_error(
          "Failed to convert mesh: " + resource);
    }

    const auto *mesh_message =
        boost::get<shape_msgs::msg::Mesh>(&shape_message);

    if (!mesh_message ||
        mesh_message->vertices.empty() ||
        mesh_message->triangles.empty()) {
      throw std::runtime_error(
          "Invalid mesh geometry for object: " + id);
    }

    moveit_msgs::msg::CollisionObject object;

    object.id = id;
    object.header.frame_id = frame;
    object.pose.orientation.w = 1.0;

    object.meshes.push_back(*mesh_message);
    object.mesh_poses.push_back(read_pose(prefix, id));

    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    RCLCPP_INFO(
        get_logger(),
        "Configured mesh '%s': %zu vertices, %zu triangles",
        id.c_str(),
        mesh_message->vertices.size(),
        mesh_message->triangles.size());

    return object;
  }

  std::vector<geometry_msgs::msg::TransformStamped>
    workcell_transforms_;

  std::unique_ptr<tf2_ros::TransformBroadcaster>
      tf_broadcaster_;

  rclcpp::TimerBase::SharedPtr tf_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<WorkcellNode>();

    node->apply_workcell();
    rclcpp::spin(node);

  } catch (const std::exception &e) {
    RCLCPP_ERROR(
        rclcpp::get_logger("dental_workcell"),
        "Workcell startup failed: %s",
        e.what());

    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
