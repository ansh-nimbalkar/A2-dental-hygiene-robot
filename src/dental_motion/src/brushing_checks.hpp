#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace dental_motion {
struct BrushStroke {
  double amplitude = .002;
  int64_t cycles = 10;
  double speed = .030;
  void validate() const {
    if (!std::isfinite(amplitude) || amplitude < .00025 || amplitude > .002 ||
        cycles < 1 || cycles > 10 || !std::isfinite(speed) || speed < .0005 ||
        speed > .03)
      throw std::runtime_error("Invalid brushing stroke: amplitude 0.25-2 mm, "
                               "cycles 1-10, speed 0.5-30 mm/s");
  }
};
inline std::vector<Eigen::Vector3d>
brush_points(const Eigen::Vector3d &point, const Eigen::Vector3d &normal,
             const Eigen::Isometry3d &tooth,
             const Eigen::Isometry3d &initial_tip, const BrushStroke &stroke,
             double standoff = 0.) {
  stroke.validate();
  if (!std::isfinite(standoff) ||
      (standoff != 0 && (standoff < .01 || standoff > .03)))
    throw std::runtime_error("Rehearsal standoff must be 10-30 mm");
  if (!tooth.matrix().allFinite() || !initial_tip.matrix().allFinite() ||
      !point.allFinite() || !normal.allFinite() ||
      std::abs(normal.norm() - 1.) > .01)
    throw std::runtime_error("Invalid brushing point/normal");
  const Eigen::Vector3d n = normal.normalized(),
                        local = tooth.inverse() * point;
  constexpr double half = .00275;
  if (std::abs(local.x()) > half || std::abs(local.y()) > half ||
      std::abs(local.z()) > .005 || n.dot(tooth.linear().col(2)) < .98)
    throw std::runtime_error(
        "Brushing target is outside the measured crown bounds");
  const Eigen::Vector3d offset = initial_tip.translation() - point;
  const double gap = offset.dot(n);
  if (gap < .005 || gap > .03 || (offset - n * gap).norm() > .0025 ||
      initial_tip.linear().col(2).dot(-n) < .98)
    throw std::runtime_error(
        "Start brushing from the aligned 5-30 mm non-contact hover");
  if (standoff > 0 && gap < standoff - .00025)
    throw std::runtime_error(
        "Rehearsal must start at or above its non-contact standoff");
  const Eigen::Vector3d surface = point + standoff * n;
  Eigen::Vector3d tangent = tooth.linear().col(0);
  tangent -= n * tangent.dot(n);
  tangent.normalize();
  const Eigen::Vector3d direction = tooth.linear().transpose() * tangent;
  double lo = -stroke.amplitude, hi = stroke.amplitude;
  for (int axis = 0; axis < 2; ++axis)
    if (std::abs(direction[axis]) > 1e-9) {
      double a = (-half - local[axis]) / direction[axis],
             b = (half - local[axis]) / direction[axis];
      if (a > b)
        std::swap(a, b);
      lo = std::max(lo, a);
      hi = std::min(hi, b);
    }
  if (hi - lo < .0005)
    throw std::runtime_error(
        "Insufficient crown area for a bounded brush stroke");
  // Every contact point stays in the measured surface plane: zero intentional
  // compression.
  std::vector<Eigen::Vector3d> points{surface};
  for (int64_t i = 0; i < stroke.cycles; ++i) {
    points.push_back(surface + lo * tangent);
    points.push_back(surface + hi * tangent);
  }
  points.push_back(surface);
  points.push_back(initial_tip.translation());
  return points;
}

struct ForceReading {
  Eigen::Vector3d force = Eigen::Vector3d::Zero();
  std::string frame;
  double stamp = 0.;
  double received = 0.;
};
inline std::string force_fault(const ForceReading &reading,
                               const Eigen::Vector3d &baseline,
                               const std::string &frame, double limit,
                               double ros_now, double steady_now) {
  if (!std::isfinite(limit) || limit <= 0)
    return "Contact force limit is not configured";
  if (reading.frame.empty() || reading.frame != frame ||
      !reading.force.allFinite() || !baseline.allFinite())
    return "Contact wrench is invalid or changed frame";
  if (!std::isfinite(reading.stamp) || reading.stamp <= 0 ||
      ros_now - reading.stamp > .25 || ros_now - reading.stamp < -.1 ||
      steady_now - reading.received > .25)
    return "Contact wrench stream is stale";
  if ((reading.force - baseline).norm() > limit)
    return "Contact force limit exceeded";
  return {};
}
} // namespace dental_motion
