#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace dental_motion {
constexpr double full_turn = 2.0 * 3.141592653589793;

// Choose a winding before planning; never rewrite a completed trajectory.
inline double nearest_revolute_position(double goal, double start,
    double lower = -std::numeric_limits<double>::infinity(),
    double upper = std::numeric_limits<double>::infinity()) {
  if (!std::isfinite(goal) || !std::isfinite(start) || std::isnan(lower) ||
      std::isnan(upper) || lower > upper)
    throw std::invalid_argument("Invalid revolute joint position/bounds");
  const double first = std::ceil((lower-goal)/full_turn);
  const double last = std::floor((upper-goal)/full_turn);
  if (first > last) throw std::invalid_argument("No equivalent joint position within bounds");
  const double winding = std::clamp(std::round((start-goal)/full_turn), first, last);
  return goal + winding*full_turn;
}

struct JointTravel {
  double total = 0.;
  double wrist = 0.;
  // Penalise wrist travel twice, while retaining a whole-arm motion penalty.
  double cost() const { return total + wrist; }
};
inline JointTravel joint_travel(const std::vector<std::string> &names,
    const std::vector<double> &from, const std::vector<double> &to) {
  if (names.size()!=from.size() || from.size()!=to.size())
    throw std::invalid_argument("Inconsistent joint dimensions");
  JointTravel result;
  for (std::size_t i=0;i<names.size();++i) {
    const double delta=std::abs(to[i]-from[i]);
    if (!std::isfinite(delta)) throw std::invalid_argument("Non-finite joint travel");
    result.total+=delta;
    if (names[i].find("wrist_")!=std::string::npos) result.wrist+=delta;
  }
  return result;
}
template <typename Trajectory>
JointTravel trajectory_travel(const Trajectory &trajectory) {
  JointTravel result;
  for (std::size_t i=1;i<trajectory.points.size();++i) {
    const auto step=joint_travel(trajectory.joint_names,
        trajectory.points[i-1].positions,trajectory.points[i].positions);
    result.total+=step.total; result.wrist+=step.wrist;
  }
  return result;
}

template <typename Plan>
bool trajectory_within_joint_limit(
    const Plan &plan,
    double max_excursion_rad,
    std::string &reason) {

  const auto &trajectory = plan.trajectory_.joint_trajectory;

  if (trajectory.joint_names.empty() || trajectory.points.empty()) {
    reason = "Trajectory is empty or incomplete";
    return false;
  }

  const auto &start = trajectory.points.front().positions;

  if (start.size() != trajectory.joint_names.size()) {
    reason = "Invalid trajectory joint dimensions";
    return false;
  }
  // MoveIt may return one point when the requested pose is already reached.
  // Accept it only if every raw joint value matches the recorded robot start.
  if(trajectory.points.size()==1){
    const auto &state=plan.start_state_.joint_state;
    for(std::size_t i=0;i<trajectory.joint_names.size();++i){
      const auto found=std::find(state.name.begin(),state.name.end(),trajectory.joint_names[i]);
      const auto index=std::distance(state.name.begin(),found);
      if(found==state.name.end() || static_cast<std::size_t>(index)>=state.position.size() ||
         !std::isfinite(start[i]) || !std::isfinite(state.position[index]) ||
         std::abs(start[i]-state.position[index])>1e-4){
        reason="Single-point trajectory does not match the robot start";return false;
      }
    }
    return true;
  }

  double peak = 0.;
  std::size_t peak_joint = 0;
  for (const auto &point : trajectory.points) {
    if (point.positions.size() != start.size()) {
      reason = "Inconsistent trajectory waypoint dimensions";
      return false;
    }

    for (std::size_t i = 0; i < start.size(); ++i) {
      // Use raw joint-angle differences, not modulo 2*pi.
      // This detects an encoded full revolution.
      const double excursion =
          std::abs(point.positions[i] - start[i]);

      if (!std::isfinite(excursion)) {
        reason = "Non-finite trajectory joint position: " + trajectory.joint_names[i];
        return false;
      }
      if (excursion > peak) { peak = excursion; peak_joint = i; }
    }
  }

  if (peak > max_excursion_rad) {
    constexpr double degrees = 180.0 / 3.141592653589793;
    reason = "Excessive joint movement: " + trajectory.joint_names[peak_joint] +
        " (peak " + std::to_string(peak * degrees) + " degrees, limit " +
        std::to_string(max_excursion_rad * degrees) + " degrees)";
    return false;
  }

  return true;
}
} // namespace dental_motion
