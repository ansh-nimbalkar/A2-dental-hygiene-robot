#pragma once
#include <Eigen/Geometry>
#include <stdexcept>

namespace dental_motion {
// The two image headings share the same optical centre, viewing direction and
// jaw/rack axis. Rotate the camera, then recover the offset tool pose. Rotating
// tool0 in place would move this wrist camera and change the intended view.
inline Eigen::Isometry3d opposite_view(const Eigen::Isometry3d &base_from_tool,
                                     const Eigen::Isometry3d &tool_from_optical) {
  const Eigen::Isometry3d view = base_from_tool * tool_from_optical;
  if (!view.matrix().allFinite() || view.linear()(2, 2) > -std::cos(M_PI / 6))
    throw std::invalid_argument("View planning requires a camera facing within 30 degrees of vertically down");
  Eigen::Isometry3d flip = Eigen::Isometry3d::Identity();
  flip.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return view * flip * tool_from_optical.inverse();
}
}  // namespace dental_motion
