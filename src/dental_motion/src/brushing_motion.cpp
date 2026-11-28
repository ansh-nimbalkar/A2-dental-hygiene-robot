#include "brushing_motion.hpp"
#include "joint_motion.hpp"
#include "moveit/planning_scene/planning_scene.h"
#include "moveit/robot_state/cartesian_interpolator.h"
#include "moveit/robot_state/conversions.h"
#include "moveit/robot_trajectory/robot_trajectory.h"
#include "moveit/trajectory_processing/iterative_time_parameterization.h"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include <chrono>
#include <tf2/time.h>
#include <thread>

namespace dental_motion {
namespace {
double steady_seconds() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
Eigen::Isometry3d eigen_transform(const geometry_msgs::msg::Transform &t) {
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() =
      Eigen::Quaterniond(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z)
          .normalized()
          .toRotationMatrix();
  out.translation() =
      Eigen::Vector3d(t.translation.x, t.translation.y, t.translation.z);
  return out;
}
} // namespace
BrushingMotion::BrushingMotion(rclcpp::Node &node) : node_(node) {
  setting<bool>("allow_real_contact_execution", false);
  setting<double>("brushing.surface_offset_m", .004);
  setting<double>("brushing.stroke_amplitude_m", .0025);
  setting<int>("brushing.cycles", 10);
  setting<double>("brushing.speed_mps", .035);
  setting<double>("brushing.stroke_acceleration_scaling", .35);
  setting<double>("brushing.approach_speed_mps", .003);
  setting<double>("brushing.maximum_force_n", 0.);
  const auto topic = setting<std::string>(
      "brushing.wrench_topic", "/force_torque_sensor_broadcaster/ft_data");
  tf_ = std::make_unique<tf2_ros::Buffer>(node_.get_clock());
  listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_, &node_, true);
  lock_sub_ = node_.create_subscription<std_msgs::msg::Bool>(
      "/dental/workcell/jaw_locked", rclcpp::QoS(1).transient_local(),
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        const bool previous = locked_.exchange(m->data);
        if (m->data && !previous)
          lock_epoch_ = node_.now().nanoseconds();
        if (!m->data && previous) {
          visualization_msgs::msg::Marker clear;
          clear.action = clear.DELETEALL;
          visualization_msgs::msg::MarkerArray message;
          message.markers.push_back(clear);
          path_pub_->publish(message);
        }
        if (!m->data && executing_) {
          std::lock_guard<std::mutex> lock(mutex_);
          fault_ = "Jaw localisation unlocked during brushing";
        }
      });
  wrench_sub_ = node_.create_subscription<geometry_msgs::msg::WrenchStamped>(
      topic, rclcpp::SensorDataQoS(),
      [this](geometry_msgs::msg::WrenchStamped::ConstSharedPtr m) {
        ForceReading r{
            {m->wrench.force.x, m->wrench.force.y, m->wrench.force.z},
            m->header.frame_id,
            rclcpp::Time(m->header.stamp).seconds(),
            steady_seconds()};
        std::lock_guard<std::mutex> lock(mutex_);
        readings_.push_back(r);
        while (readings_.size() > 64)
          readings_.pop_front();
        if (executing_ && limit_ > 0 && fault_.empty())
          fault_ = force_fault(r, baseline_, baseline_frame_, limit_,
                               node_.now().seconds(), steady_seconds());
      });
  path_pub_ = node_.create_publisher<visualization_msgs::msg::MarkerArray>(
      "/dental/motion/brushing_path", rclcpp::QoS(1).transient_local());
  trajectory_pub_ = node_.create_publisher<moveit_msgs::msg::DisplayTrajectory>(
      "/display_planned_path", 10);
}
bool BrushingMotion::validate(const Action::Goal &g,
                              std::string &reason) const {
  if (recovery_required_) {
    reason = "Contact recovery required: clear the brush and call "
             "/dental/supervisor/reset_after_stop before requesting motion";
    return false;
  }
  const auto &p = g.target.finding.position;
  const auto &n = g.target.finding.surface_normal;
  const auto &id = g.target.finding.tooth_id;
  const bool tooth =
      id == "tooth_10" || (id.size() == 8 && id.substr(0, 7) == "tooth_0" &&
                           id[7] >= '1' && id[7] <= '9');
  if (g.tool_id != "toothbrush" || g.target.header.frame_id != "base_link" ||
      !tooth || !Eigen::Vector3d(p.x, p.y, p.z).allFinite() ||
      !Eigen::Vector3d(n.x, n.y, n.z).allFinite() ||
      std::abs(Eigen::Vector3d(n.x, n.y, n.z).norm() - 1.) > .01 ||
      !std::isfinite(g.target.finding.confidence) ||
      g.target.finding.confidence < .75 || g.target.finding.confidence > 1.) {
    reason = "Invalid calibrated toothbrush/target/normal";
    return false;
  }
  if (!locked_) {
    reason = "Lock a stable jaw scene before brushing";
    return false;
  }
  const auto stamp = rclcpp::Time(g.target.header.stamp).nanoseconds();
  if (stamp <= 0 || stamp < lock_epoch_.load() - 700000000 ||
      stamp > node_.now().nanoseconds() + 100000000) {
    reason = "Brushing target does not belong to the current locked jaw scene";
    return false;
  }
  if (g.execute) {
    const bool real = node_.get_parameter("robot_mode").as_string() == "real";
    const auto permission =
        real ? "allow_real_execution" : "allow_fake_execution";
    if (!node_.get_parameter(permission).as_bool()) {
      reason = "Motion execution permission is disabled";
      return false;
    }
    if (real && !g.noncontact_rehearsal &&
        !node_.get_parameter("allow_real_contact_execution").as_bool()) {
      reason = "Real contact requires explicit contact-execution permission";
      return false;
    }
  }
  return true;
}
bool BrushingMotion::reset_recovery(std::string &reason) {
  std::lock_guard<std::mutex> lock(mutex_);
  if(!active_.expired()){reason="Brushing action is still active";return false;}
  // Called only after the motion owner verifies two stationary joint states.
  // Clearing readings forces the next contact pass to obtain a new baseline.
  executing_=false;recovery_required_=false;fault_.clear();readings_.clear();limit_=0.;
  reason="Stationary motion and operator-confirmed brush clearance acknowledged";
  return true;
}
void BrushingMotion::phase(const std::shared_ptr<Handle> &h,
                           const std::string &value) {
  auto feedback = std::make_shared<Action::Feedback>();
  feedback->phase = value;
  h->publish_feedback(feedback);
}
std::string BrushingMotion::fault() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!locked_ && fault_.empty())
    fault_ = "Jaw localisation unlocked during brushing";
  if (fault_.empty() && limit_ > 0) {
    if (readings_.empty())
      fault_ = "Contact wrench is unavailable";
    else
      fault_ = force_fault(readings_.back(), baseline_, baseline_frame_, limit_,
                           node_.now().seconds(), steady_seconds());
  }
  return fault_;
}
void BrushingMotion::watchdog(Group *group) {
  std::shared_ptr<Handle> handle;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    handle = active_.lock();
  }
  if (executing_ && group &&
      (recovery_required_ ||
       (handle && (handle->is_canceling() || !fault().empty()))))
    group->stop();
}
void BrushingMotion::arm_force_guard() {
  const double requested =
      node_.get_parameter("brushing.maximum_force_n").as_double();
  if (!std::isfinite(requested) || requested < 0)
    throw std::runtime_error("Invalid contact-force cutoff");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    limit_ = requested;
    fault_.clear();
  }
  if (requested == 0)
    return; // Position-controlled brushing: no wrench baseline or force guard.
  const double not_before = node_.now().seconds() + .2;
  const double deadline = steady_seconds() + 3.;
  while (rclcpp::ok() && steady_seconds() < deadline) {
    std::vector<ForceReading> samples;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto &r : readings_)
        if (r.stamp >= not_before && r.force.allFinite() && !r.frame.empty() &&
            node_.now().seconds() - r.stamp < .25)
          samples.push_back(r);
    }
    if (samples.size() >= 10) {
      samples.erase(samples.begin(), samples.end() - 10);
      Eigen::Vector3d baseline = Eigen::Vector3d::Zero();
      for (const auto &r : samples) {
        if (r.frame != samples[0].frame)
          throw std::runtime_error("Contact wrench changed frame");
        baseline += r.force;
      }
      baseline /= samples.size();
      for (const auto &r : samples)
        if ((r.force - baseline).norm() > requested * .5)
          throw std::runtime_error(
              "Wrench baseline is too noisy for the configured force cutoff");
      std::lock_guard<std::mutex> lock(mutex_);
      baseline_ = baseline;
      baseline_frame_ = samples.back().frame;
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  throw std::runtime_error(
      "No fresh stable wrench baseline; real contact was not started");
}
void BrushingMotion::display_path(const std::vector<Eigen::Vector3d> &points,
                                  const Eigen::Isometry3d &base,
                                  bool rehearsal) {
  visualization_msgs::msg::Marker m;
  m.header.frame_id = "base_link";
  m.header.stamp = node_.now();
  m.ns = "brush_stroke";
  m.id = 0;
  m.type = m.LINE_STRIP;
  m.action = m.ADD;
  m.pose.orientation.w = 1;
  m.scale.x = .001;
  m.color.g = .9;
  m.color.b = 1.;
  m.color.a = 1.;
  for (const auto &p : points) {
    const Eigen::Vector3d q = base.inverse() * p;
    geometry_msgs::msg::Point v;
    v.x = q.x();
    v.y = q.y();
    v.z = q.z();
    m.points.push_back(v);
  }
  visualization_msgs::msg::MarkerArray out;
  out.markers.push_back(m);
  auto label = m;
  label.id = 1;
  label.type = label.TEXT_VIEW_FACING;
  label.points.clear();
  label.pose.position = m.points.front();
  label.pose.position.z += .025;
  label.scale.x = 0.;
  label.scale.y = 0.;
  label.scale.z = .010;
  label.text = rehearsal ? "REHEARSAL +10 mm" : "CONTACT BRUSHING";
  out.markers.push_back(label);
  path_pub_->publish(out);
}
void BrushingMotion::run(
    const std::shared_ptr<Handle> &handle, Group &group,
    const std::function<bool(std::string &)> &execution_ready,
    const std::function<void()> &release_motion) {
  auto result = std::make_shared<Action::Result>();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_ = handle;
    fault_.clear();
    limit_ = 0;
  }
  try {
    const auto goal = handle->get_goal();
    std::string reason;
    if (!validate(*goal, reason))
      throw std::runtime_error(reason);
    const bool rehearsal = goal->noncontact_rehearsal;
    const double surface_offset=node_.get_parameter("brushing.surface_offset_m").as_double();
    if(!std::isfinite(surface_offset) || surface_offset<0 || surface_offset>.01)
      throw std::runtime_error("brushing.surface_offset_m must be 0-10 mm outwards from the tooth");
    const double stroke_height=rehearsal?.01:surface_offset;
    phase(handle, rehearsal ? "PLANNING_NONCONTACT_REHEARSAL"
                            : "PLANNING_BRUSH_STROKE");
    auto current = group.getCurrentState(2.);
    if (!current)
      throw std::runtime_error("Current robot state unavailable for brushing");
    const auto model = group.getRobotModel();
    const auto *joints = model->getJointModelGroup(group.getName());
    const auto *tool = model->getLinkModel("tool0");
    const auto *tip = model->getLinkModel("dental_brush_tip");
    if (!tool || !tip || !model->getLinkModel("dental_ee_bristles"))
      throw std::runtime_error(
          "Separate bristle collision link/TCP is required");
    const Eigen::Isometry3d base = current->getGlobalLinkTransform("base_link");
    const Eigen::Isometry3d initial_tip = current->getGlobalLinkTransform(tip);
    const Eigen::Isometry3d tool_from_tip =
        current->getGlobalLinkTransform(tool).inverse() * initial_tip;
    const auto tf =
        tf_->lookupTransform("base_link", goal->target.finding.tooth_id,
                             tf2::TimePointZero, tf2::durationFromSec(1));
    const Eigen::Isometry3d tooth = base * eigen_transform(tf.transform);
    const auto &p = goal->target.finding.position;
    const auto &n = goal->target.finding.surface_normal;
    BrushStroke stroke{
        node_.get_parameter("brushing.stroke_amplitude_m").as_double(),
        node_.get_parameter("brushing.cycles").as_int(),
        node_.get_parameter("brushing.speed_mps").as_double()};
    const auto points =
        brush_points(base * Eigen::Vector3d(p.x, p.y, p.z),
                     base.linear() * Eigen::Vector3d(n.x, n.y, n.z), tooth,
                     initial_tip, stroke, stroke_height);
    using Scene = moveit_msgs::srv::GetPlanningScene;
    auto client = node_.create_client<Scene>("/get_planning_scene");
    if (!client->wait_for_service(std::chrono::seconds(2)))
      throw std::runtime_error("Brushing scene service unavailable");
    auto request = std::make_shared<Scene::Request>();
    request->components.components = 0x3ff;
    auto future = client->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready)
      throw std::runtime_error("Brushing scene snapshot timed out");
    planning_scene::PlanningScene scene(model);
    if (!scene.setPlanningSceneMsg(future.get()->scene) ||
        !scene.getWorld()->hasObject("jaw_model"))
      throw std::runtime_error(
          "Brushing requires the complete jaw/workcell scene");
    // CurrentStateMonitor supplies joints only. Keep scene-owned attached tools
    // in the states checked by the Cartesian interpolator.
    auto with_attachments=std::make_shared<moveit::core::RobotState>(scene.getCurrentState());
    std::vector<double> measured_positions;
    current->copyJointGroupPositions(joints,measured_positions);
    with_attachments->setJointGroupPositions(joints,measured_positions);
    with_attachments->update();current=with_attachments;
    // Local planning snapshot only: never weaken the live planning scene.
    if (!rehearsal)
      scene.getAllowedCollisionMatrixNonConst().setEntry(
          node_.has_parameter("enable_tool_return") && node_.get_parameter("enable_tool_return").as_bool()
            ? "dental_tool_bristles" : "dental_ee_bristles", "jaw_model", true);
    if (!current->satisfiesBounds(joints) ||
        scene.isStateColliding(*current, group.getName()))
      throw std::runtime_error(
          "Brushing initial state is in collision or outside joint bounds");
    const double approach_speed =
        node_.get_parameter("brushing.approach_speed_mps").as_double();
    const double stroke_acceleration=node_.get_parameter("brushing.stroke_acceleration_scaling").as_double();
    if(!std::isfinite(stroke_acceleration) || stroke_acceleration<=0 || stroke_acceleration>1.)
      throw std::runtime_error("Brushing stroke acceleration scaling must be in (0,1]");
    if (!std::isfinite(approach_speed) || approach_speed < .0005 ||
        approach_speed > .01)
      throw std::runtime_error("Contact approach speed must be 0.5-10 mm/s");
    Group::Plan plan;
    moveit::core::robotStateToRobotStateMsg(*current, plan.start_state_);
    auto start = *current;
    double elapsed = 0.;
    // Time each straight leg independently. A slow approach or a reversal must
    // not multiply the duration of every other stroke in the complete pass.
    for (std::size_t leg = 0; leg < points.size(); ++leg) {
      const auto from = start.getGlobalLinkTransform(tip).translation();
      // Ignore sub-50 micrometre pose residuals: IK may correctly return the
      // same joint state when rehearsal starts exactly at its hover plane.
      if ((from - points[leg]).norm() < .00005)
        continue;
      auto pose = initial_tip;
      pose.translation() = points[leg];
      const std::vector<double> stopped(joints->getVariableCount(), 0.);
      start.setJointGroupVelocities(joints, stopped);
      start.setJointGroupAccelerations(joints, stopped);
      std::vector<moveit::core::RobotStatePtr> states;
      const auto valid = [&](moveit::core::RobotState *state,
                             const moveit::core::JointModelGroup *g,
                             const double *values) {
        state->setJointGroupPositions(g, values);
        state->update();
        return state->satisfiesBounds(g) &&
               !scene.isStateColliding(*state, group.getName());
      };
      const double fraction =
          moveit::core::CartesianInterpolator::computeCartesianPath(
              &start, joints, states, tool, EigenSTL::vector_Isometry3d{pose},
              true, moveit::core::MaxEEFStep(.0005),
              moveit::core::JumpThreshold(.15, .01), valid,
              kinematics::KinematicsQueryOptions(),
              kinematics::KinematicsBase::IKCostFn(), tool_from_tip);
      if (!std::isfinite(fraction) || fraction < .99999)
        throw std::runtime_error("Complete collision-checked "
                                 "brush/contact/retract path is unavailable");
      robot_trajectory::RobotTrajectory timed(model, group.getName());
      for (const auto &state : states)
        if (timed.empty() ||
            state->distance(timed.getLastWayPoint(), joints) > 1e-10)
          timed.addSuffixWayPoint(*state, 0.);
      trajectory_processing::IterativeParabolicTimeParameterization timing;
      const bool approach_leg=leg==0 || leg+1==points.size();
      if (timed.getWayPointCount() < 2 ||
          !timing.computeTimeStamps(timed,approach_leg?.10:.20,approach_leg?.10:stroke_acceleration))
        throw std::runtime_error(
            "Brush trajectory timing failed on leg " + std::to_string(leg) +
            " (" + std::to_string(timed.getWayPointCount()) + " waypoints)");
      const double speed = approach_leg
                               ? approach_speed
                               : stroke.speed;
      double scale = 1.;
      for (std::size_t i = 0; i < timed.getWayPointCount(); ++i) {
        const auto &state = timed.getWayPoint(i);
        if (!state.satisfiesBounds(joints) ||
            scene.isStateColliding(state, group.getName()))
          throw std::runtime_error(
              "Timed brush trajectory failed collision/bounds checks");
        if (i) {
          const double dt = timed.getWayPointDurationFromPrevious(i);
          const double distance =
              (state.getGlobalLinkTransform(tip).translation() -
               timed.getWayPoint(i - 1)
                   .getGlobalLinkTransform(tip)
                   .translation())
                  .norm();
          if (!std::isfinite(dt) || dt <= 0)
            throw std::runtime_error("Brush trajectory has invalid timing");
          scale = std::max(scale, 2 * distance / (dt * speed));
        }
        Eigen::MatrixXd jacobian;
        std::vector<double> velocities;
        state.copyJointGroupVelocities(joints, velocities);
        if (!state.getJacobian(joints, tool, tool_from_tip.translation(),
                               jacobian))
          throw std::runtime_error("Brush TCP Jacobian unavailable");
        const Eigen::VectorXd qd = Eigen::Map<const Eigen::VectorXd>(
            velocities.data(), velocities.size());
        scale = std::max(scale, (jacobian.topRows(3) * qd).norm() / speed);
      }
      moveit_msgs::msg::RobotTrajectory message;
      timed.getRobotTrajectoryMsg(message);
      auto &trajectory = message.joint_trajectory;
      // Stop at direction changes with zero boundary velocity/acceleration.
      for (auto *point :
           {&trajectory.points.front(), &trajectory.points.back()}) {
        point->velocities.assign(joints->getVariableCount(), 0.);
        point->accelerations.assign(joints->getVariableCount(), 0.);
      }
      const double duration =
          rclcpp::Duration(trajectory.points.back().time_from_start).seconds() *
          scale;
      if (!std::isfinite(duration) || duration <= 0 || !std::isfinite(scale))
        throw std::runtime_error("Invalid brush segment timing");
      auto &complete = plan.trajectory_.joint_trajectory;
      if (complete.points.empty()) {
        complete.header = trajectory.header;
        complete.joint_names = trajectory.joint_names;
      }
      for (std::size_t i = complete.points.empty() ? 0 : 1;
           i < trajectory.points.size(); ++i) {
        auto point = trajectory.points[i];
        point.time_from_start = static_cast<builtin_interfaces::msg::Duration>(
            rclcpp::Duration::from_seconds(
                elapsed +
                rclcpp::Duration(point.time_from_start).seconds() * scale));
        for (auto &v : point.velocities)
          v /= scale;
        for (auto &a : point.accelerations)
          a /= scale * scale;
        complete.points.push_back(point);
      }
      elapsed += duration;
      start = timed.getLastWayPoint();
    }
    if (plan.trajectory_.joint_trajectory.points.size() < 2)
      throw std::runtime_error("Brushing path is empty");
    const double cap =
        node_.get_parameter("max_real_joint_excursion_rad").as_double();
    if (!std::isfinite(cap) || cap < 0 || cap > 3.141592653589793)
      throw std::runtime_error("Invalid commissioning joint cap");
    const double window=joint_window_limit(
        node_.get_parameter("max_joint_excursion_rad").as_double(),
        node_.get_parameter("robot_mode").as_string()=="real"?cap:0.);
    if (!trajectory_within_joint_limit(plan, window, reason))
      throw std::runtime_error("Brush trajectory rejected: " + reason);
    RCLCPP_INFO(
        node_.get_logger(),
        "%s path: %zu waypoints, %.2f s, stroke %.1f mm/s, approach/retract "
        "%.1f mm/s, stroke plane +%.1f mm",
        rehearsal ? "Non-contact rehearsal (+10 mm)" : "Brush",
        plan.trajectory_.joint_trajectory.points.size(),
        rclcpp::Duration(
            plan.trajectory_.joint_trajectory.points.back().time_from_start)
            .seconds(),
        stroke.speed * 1000., approach_speed * 1000.,stroke_height*1000.);
    result->planned = true;
    display_path(points, base, rehearsal);
    moveit_msgs::msg::DisplayTrajectory preview;
    preview.model_id = model->getName();
    preview.trajectory_start = plan.start_state_;
    preview.trajectory.push_back(plan.trajectory_);
    trajectory_pub_->publish(preview);
    if (goal->execute) {
      if (!execution_ready(reason) || !validate(*goal, reason))
        throw std::runtime_error("Contact preflight rejected: " + reason);
      if (!rehearsal) {
        if(node_.get_parameter("brushing.maximum_force_n").as_double()>0)
          phase(handle, "ZERO_LOAD_WRENCH_BASELINE");
        arm_force_guard();
        if(node_.get_parameter("brushing.maximum_force_n").as_double()==0)
          RCLCPP_INFO(node_.get_logger(),"Position-controlled brushing at +%.1f mm from the tooth; wrench monitoring disabled",stroke_height*1000.);
      }
      if (!fault().empty())
        throw std::runtime_error(fault());
      if (handle->is_canceling())
        throw std::runtime_error("Brushing cancelled before execution");
      executing_ = true;
      result->contact_started = true;
      phase(handle, rehearsal ? "REHEARSING" : "BRUSHING");
      const auto execution = group.execute(plan);
      executing_ = false;
      if (!fault().empty())
        throw std::runtime_error(fault());
      if (!static_cast<bool>(execution))
        throw std::runtime_error("Brushing execution stopped or failed");
      if (handle->is_canceling())
        throw std::runtime_error(
            "Brushing cancelled; clear the brush before acknowledging /dental/supervisor/reset_after_stop");
      result->executed = true;
    }
    if (handle->is_canceling())
      throw std::runtime_error("Brushing cancelled before completion");
    result->success = true;
    result->message =
        rehearsal
            ? (goal->execute
                   ? "Non-contact brushing rehearsal completed at 10 mm "
                     "standoff and returned to hover"
                   : "Full non-contact rehearsal planned at 10 mm standoff")
            : (goal->execute ? "Contact stroke completed and brush retracted "
                               "to non-contact hover"
                             : "Full contact/stroke/retract trajectory planned "
                               "without execution");
  } catch (const std::exception &e) {
    if (result->contact_started) {
      recovery_required_ = true;
      executing_ = true;
      group.stop();
    } else
      executing_ = false;
    result->message = e.what();
    RCLCPP_ERROR(node_.get_logger(), "Brushing stopped: %s", e.what());
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_.reset();
  }
  const bool cancelled = handle->is_canceling();
  // Release ownership before publishing a terminal result: the supervisor may
  // immediately dispatch its next waypoint from that result callback.
  release_motion();
  if (cancelled)
    handle->canceled(result);
  else if (result->success)
    handle->succeed(result);
  else
    handle->abort(result);
}
} // namespace dental_motion
