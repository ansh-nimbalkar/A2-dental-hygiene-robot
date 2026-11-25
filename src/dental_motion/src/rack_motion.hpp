#pragma once
#include <Eigen/Geometry>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_state/cartesian_interpolator.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>

namespace dental_motion {
inline Eigen::Isometry3d rack_pose(const geometry_msgs::msg::Pose &p) {
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x,
                                  p.orientation.y, p.orientation.z)
                   .normalized()
                   .toRotationMatrix();
  t.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  return t;
}
inline bool rack_cartesian(
    rclcpp::Node &node, moveit::planning_interface::MoveGroupInterface &group,
    const geometry_msgs::msg::PoseStamped &target, bool inserting, bool pickup, bool locked,
    moveit::planning_interface::MoveGroupInterface::Plan &plan,
    std::string &error) {
  try {
    const double speed =
        node.get_parameter("rack_motion_speed_mps").as_double();
    const double clearance =
        node.get_parameter("rack_release_clearance_m").as_double();
    const double approach =
        node.get_parameter("rack_approach_distance_m").as_double();
    const double extension=node.get_parameter("rack_upper_extension_m").as_double();
    if(!std::isfinite(extension) || extension<0 || extension>.020)
      throw std::runtime_error("Rack upper extension must be 0..20 mm");
    if (!std::isfinite(speed) || speed < .001 || speed > .050 ||
        !std::isfinite(clearance) || clearance < 0 || clearance > .010 ||
        !std::isfinite(approach) || approach < .100 || approach > .200)
      throw std::runtime_error("Rack speed must be 1..50 mm/s, release "
                               "clearance 0..10 mm, approach 100..200 mm");
    const double seat_z=.187+extension;
    const double release_z = seat_z + clearance, approach_z = seat_z + approach;
    if (!locked || target.header.frame_id != "base_link")
      throw std::runtime_error("Rack motion requires locked rack, correct tool "
                               "state and base_link target");
    auto state = group.getCurrentState(2.);
    if (!state)
      throw std::runtime_error("Rack motion state unavailable");
    auto model = group.getRobotModel();
    auto joints = model->getJointModelGroup(group.getName());
    auto tool = model->getLinkModel("tool0");
    auto cad = model->getLinkModel("dental_ee_cad_origin");
    auto client = node.create_client<moveit_msgs::srv::GetPlanningScene>(
        "/get_planning_scene");
    if (!client->wait_for_service(std::chrono::seconds(2)))
      throw std::runtime_error("Rack scene unavailable");
    auto request =
        std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components = 0x3ff;
    auto future = client->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready)
      throw std::runtime_error("Rack scene timeout");
    const auto message = future.get()->scene;
    const auto &attachments = message.robot_state.attached_collision_objects;
    const bool attached =
        std::any_of(attachments.begin(), attachments.end(), [](const auto &a) {
          return a.object.id == "dental_tool_body";
        });
    if (attached != (inserting != pickup))
      throw std::runtime_error("Rack insertion/withdrawal disagrees with the "
                               "verified tool attachment in MoveIt");
    planning_scene::PlanningScene scene(model);
    scene.setPlanningSceneMsg(message);
    auto object =
        std::find_if(message.world.collision_objects.begin(),
                     message.world.collision_objects.end(),
                     [](const auto &o) { return o.id == "tool_rack"; });
    if (object == message.world.collision_objects.end())
      throw std::runtime_error("Rack scene has no rack object");
    // Scene serialization uses its planning frame (usually world), not
    // necessarily base_link. Use the scene's state so attached tool geometry
    // participates in every validity check.
    state = std::make_shared<moveit::core::RobotState>(scene.getCurrentState());
    const auto base = state->getGlobalLinkTransform("base_link");
    const Eigen::Isometry3d rack = scene.getFrameTransform("tool_rack");
    const auto tool_from_cad = state->getGlobalLinkTransform(tool).inverse() *
                               state->getGlobalLinkTransform(cad);
    const auto from = rack.inverse() * state->getGlobalLinkTransform(cad);
    const auto to =
        rack.inverse() * base * rack_pose(target.pose) * tool_from_cad;
    const Eigen::Vector3d seat(.00985, 0, seat_z);
    if ((from.translation().head<2>() - seat.head<2>()).norm() > .001 ||
        (to.translation().head<2>() - seat.head<2>()).norm() > .001 ||
        Eigen::AngleAxisd(from.linear()).angle() > .02 ||
        Eigen::AngleAxisd(to.linear()).angle() > .02 ||
        (inserting ? (std::abs(from.translation().z() - approach_z) > .002 ||
                      std::abs(to.translation().z() - release_z) > .0005)
                   : (std::abs(from.translation().z() - release_z) > .002 ||
                      std::abs(to.translation().z() - approach_z) > .002)))
      throw std::runtime_error("Rack path must follow the confirmed axial "
                               "release/approach clearance corridor");
    auto normal_acm = scene.getAllowedCollisionMatrix();
    auto contact_acm = normal_acm;
    const double stored_z =
        attached
            ? seat_z
            : (rack.inverse() * scene.getFrameTransform("dental_tool_body"))
                  .translation()
                  .z();
    if (attached)
      contact_acm.setEntry("dental_tool_body", "tool_rack", true);
    else
      contact_acm.setEntry("dental_ee_cad_origin", "dental_tool_body", true);
    const auto valid = [&](moveit::core::RobotState *s,
                           const moveit::core::JointModelGroup *g,
                           const double *q) {
      s->setJointGroupPositions(g, q);
      s->update();
      const auto pose = rack.inverse() * s->getGlobalLinkTransform(cad);
      const bool contact = attached
                               ? pose.translation().z() <= seat_z+.0001
                               : pose.translation().z() <= stored_z + .030;
      scene.getAllowedCollisionMatrixNonConst() =
          contact ? contact_acm : normal_acm;
      return (pose.translation().head<2>() - seat.head<2>()).norm() < .001 &&
             Eigen::AngleAxisd(pose.linear()).angle() < .02 &&
             pose.translation().z() >= release_z - .0001 &&
             pose.translation().z() <= approach_z + .002 &&
             s->satisfiesBounds(g) &&
             !scene.isStateColliding(*s, group.getName());
    };
    std::vector<moveit::core::RobotStatePtr> states;
    const auto desired = base * rack_pose(target.pose);
    const double fraction =
        moveit::core::CartesianInterpolator::computeCartesianPath(
            state.get(), joints, states, tool,
            EigenSTL::vector_Isometry3d{desired}, true,
            moveit::core::MaxEEFStep(.0005),
            moveit::core::JumpThreshold(.15, .01), valid);
    if (fraction < .99999)
      throw std::runtime_error(
          "Complete collision-checked rack path unavailable");
    robot_trajectory::RobotTrajectory timed(model, group.getName());
    for (auto &s : states)
      timed.addSuffixWayPoint(*s, 0.);
    trajectory_processing::IterativeParabolicTimeParameterization timing;
    if (states.size() < 2 || !timing.computeTimeStamps(timed, .1, .1))
      throw std::runtime_error("Rack trajectory timing failed");
    double scale = 1.;
    for (std::size_t i = 1; i < states.size(); ++i) {
      const double dt = timed.getWayPointDurationFromPrevious(i);
      if (dt <= 0)
        throw std::runtime_error("Invalid rack timing");
      scale = std::max(
          scale, 2 *
                     (states[i]->getGlobalLinkTransform(cad).translation() -
                      states[i - 1]->getGlobalLinkTransform(cad).translation())
                         .norm() /
                     (dt * speed));
    }
    moveit::core::robotStateToRobotStateMsg(*states.front(), plan.start_state_);
    timed.getRobotTrajectoryMsg(plan.trajectory_);
    for (auto &p : plan.trajectory_.joint_trajectory.points) {
      p.time_from_start = rclcpp::Duration::from_seconds(
          rclcpp::Duration(p.time_from_start).seconds() * scale);
      for (auto &v : p.velocities)
        v /= scale;
      for (auto &a : p.accelerations)
        a /= scale * scale;
    }
    return true;
  } catch (const std::exception &e) {
    error = e.what();
    return false;
  }
}
} // namespace dental_motion
