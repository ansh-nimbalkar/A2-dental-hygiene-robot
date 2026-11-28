#include <gtest/gtest.h>
#include "view_pose.hpp"

TEST(ViewPose, PreservesOpticalCentreAndDownwardDirectionWithOffsetCamera) {
  Eigen::Isometry3d optical = Eigen::Isometry3d::Identity();
  optical.translation() = Eigen::Vector3d(-.03113, -.09924, .02460);
  optical.linear() = Eigen::AngleAxisd(.008, Eigen::Vector3d::UnitY()).toRotationMatrix();
  Eigen::Isometry3d view = Eigen::Isometry3d::Identity();
  view.translation() = Eigen::Vector3d(.52, .24, .57);
  view.linear() = (Eigen::AngleAxisd(.3, Eigen::Vector3d::UnitZ()) *
                   Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())).toRotationMatrix();
  const Eigen::Isometry3d tool = view * optical.inverse();
  const Eigen::Isometry3d alternate = dental_motion::opposite_view(tool, optical);
  const Eigen::Isometry3d alternate_view = alternate * optical;
  EXPECT_TRUE(view.translation().isApprox(alternate_view.translation(), 1e-12));
  EXPECT_TRUE(view.linear().col(2).isApprox(alternate_view.linear().col(2), 1e-12));
  EXPECT_TRUE(view.linear().col(0).isApprox(-alternate_view.linear().col(0), 1e-12));
  EXPECT_GT((tool.translation() - alternate.translation()).norm(), .20);
  EXPECT_TRUE(dental_motion::opposite_view(alternate, optical).matrix().isApprox(tool.matrix(), 1e-12));
}

TEST(ViewPose, RejectsSidewaysOrUpwardViews) {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  const Eigen::Isometry3d optical = Eigen::Isometry3d::Identity();
  EXPECT_THROW(dental_motion::opposite_view(pose, optical), std::invalid_argument);
  pose.linear() = Eigen::AngleAxisd(M_PI/2, Eigen::Vector3d::UnitX()).toRotationMatrix();
  EXPECT_THROW(dental_motion::opposite_view(pose, optical), std::invalid_argument);
}
