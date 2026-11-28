#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace dental_motion {
constexpr double full_turn = 2.0 * 3.141592653589793;

inline double joint_window_limit(double window, double commissioning = 0.) {
  if (!std::isfinite(window) || window <= 0. || window >= full_turn ||
      !std::isfinite(commissioning) || commissioning < 0. || commissioning > full_turn/2)
    throw std::invalid_argument("Joint window must be in (0, 2*pi); commissioning cap in [0, pi]");
  return commissioning > 0. ? std::min(window, commissioning) : window;
}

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

// OMPL may take a long route even when the endpoint has the nearest winding.
// Constrain each joint near the interval between its actual start and goal.
inline std::pair<double,double> joint_path_interval(double start,double goal,double window,double margin) {
  joint_window_limit(window);
  if(!std::isfinite(start) || !std::isfinite(goal) || !std::isfinite(margin) || margin<0 || margin>full_turn/8 ||
     std::abs(goal-start)>window+1e-9)
    throw std::invalid_argument("Invalid joint path interval or goal outside joint window");
  return {std::max(start-window,std::min(start,goal)-margin),
          std::min(start+window,std::max(start,goal)+margin)};
}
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

// Bound complete raw travel to a half turn, and excess travel over the endpoint
// distance to 30 degrees by default. Intentional repeated brushing strokes are
// checked separately and are not subject to these transit-only travel bounds.
template <typename Trajectory>
bool transit_without_joint_loops(const Trajectory &trajectory, std::string &reason,
    double max_travel=full_turn/2,double max_detour=full_turn/12) {
  if(!std::isfinite(max_travel) || max_travel<=0 || max_travel>full_turn/2 ||
     !std::isfinite(max_detour) || max_detour<0 || max_detour>full_turn/4)
    throw std::invalid_argument("Transit travel must be <= pi; detour must be <= pi/2");
  if(trajectory.points.empty()){reason="Empty transit";return false;}
  std::vector<double> travel(trajectory.joint_names.size(),0.);
  for (std::size_t p=0;p<trajectory.points.size();++p) {
    const auto &point=trajectory.points[p].positions;
    if (point.size()!=travel.size()) { reason="Invalid transit joint dimensions";return false; }
    for (std::size_t j=0;j<travel.size();++j) {
      if (!std::isfinite(point[j])) { reason="Non-finite transit joint position";return false; }
      if (p) travel[j]+=std::abs(point[j]-trajectory.points[p-1].positions[j]);
      if (travel[j]>max_travel+1e-6) {
        reason="Excessive cumulative transit joint travel: "+trajectory.joint_names[j]+
            " (travel "+std::to_string(travel[j]*180./(full_turn/2))+" degrees)";
        return false;
      }
    }
  }
  for(std::size_t j=0;j<travel.size();++j){
    const double direct=std::abs(trajectory.points.back().positions[j]-trajectory.points.front().positions[j]);
    if(travel[j]-direct>max_detour+1e-6){
      reason="Unnecessary joint detour: "+trajectory.joint_names[j]+" (extra "+
          std::to_string((travel[j]-direct)*180./(full_turn/2))+" degrees)";return false;
    }
  }
  return true;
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
