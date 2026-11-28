#pragma once
#include <tf2/LinearMath/Matrix3x3.h>
#include <cmath>
#include <stdexcept>

namespace dental_supervisor {
// Match the existing tooth-X stroke axis, with bristles facing the crown.
// The two parallel headings are equivalent; choose the nearer full rotation.
inline tf2::Matrix3x3 tooth_aligned_rotation(const tf2::Vector3 &outward,
                                            const tf2::Matrix3x3 &tooth,
                                            const tf2::Matrix3x3 &current_tip) {
  for(int i=0;i<3;++i){
    if(!std::isfinite(outward[i]))throw std::runtime_error("Invalid tooth normal");
    for(int j=0;j<3;++j)
      if(!std::isfinite(tooth[i][j]) || !std::isfinite(current_tip[i][j]))
        throw std::runtime_error("Invalid tooth/brush rotation");
  }
  if(outward.length2()<1e-12)throw std::runtime_error("Missing tooth normal");
  const auto z=-outward.normalized();
  auto x=tooth.getColumn(0)-z*tooth.getColumn(0).dot(z);
  if(x.length2()<1e-12)throw std::runtime_error("Tooth axis is parallel to the surface normal");
  x.normalize();
  const auto y=z.cross(x).normalized();
  x=y.cross(z).normalized();
  const tf2::Matrix3x3 first(x.x(),y.x(),z.x(),x.y(),y.y(),z.y(),x.z(),y.z(),z.z());
  const tf2::Matrix3x3 opposite(-x.x(),-y.x(),z.x(),-x.y(),-y.y(),z.y(),-x.z(),-y.z(),z.z());
  tf2::Quaternion reference,a,b;
  current_tip.getRotation(reference);first.getRotation(a);opposite.getRotation(b);
  return reference.angleShortestPath(b)<reference.angleShortestPath(a)?opposite:first;
}
} // namespace dental_supervisor
