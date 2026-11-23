#include "dental_perception/vision.hpp"
#include <gtest/gtest.h>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace dp = dental_perception;
class InspectionTest : public ::testing::Test {
protected:
  dp::Camera camera{{600, 0, 160, 0, 600, 120, 0, 0, 1},
                    cv::Mat::zeros(5, 1, CV_64F), 320, 240};
  cv::Mat rgb = cv::Mat(240, 320, CV_8UC3, cv::Scalar(240, 240, 240));
  cv::Mat depth = cv::Mat(240, 320, CV_32F, cv::Scalar(.3));
  std::vector<dp::Tooth> teeth{{"tooth_01", {{1, 0, 0, 0, -1, 0, 0, 0, -1}, {0, 0, .3}}}};
};
TEST_F(InspectionTest, CleanNeedsValidSurfaceDepth) {
  EXPECT_TRUE(dp::inspect(rgb, depth, camera, teeth).findings.empty());
  depth.setTo(0);
  EXPECT_THROW(dp::inspect(rgb, depth, camera, teeth), std::runtime_error);
}
TEST_F(InspectionTest, BlackSpotHasMeasuredPositionNormalAndTooth) {
  cv::rectangle(rgb, {158, 118}, {162, 122}, cv::Scalar(10, 10, 10), -1);
  auto result = dp::inspect(rgb, depth, camera, teeth);
  ASSERT_EQ(result.findings.size(), 1u);
  EXPECT_EQ(result.findings[0].tooth_id, "tooth_01");
  EXPECT_LT(cv::norm(result.findings[0].point - cv::Vec3d(0, 0, .3)), .0005);
  EXPECT_NEAR(result.findings[0].normal[2], -1, 1e-9);
  EXPECT_GT(result.findings[0].confidence, .85);
}
TEST_F(InspectionTest, GapAndMarkerOutsideCrownAreExcluded) {
  cv::rectangle(rgb, {0, 0}, {140, 239}, cv::Scalar(0, 0, 0), -1);
  EXPECT_TRUE(dp::inspect(rgb, depth, camera, teeth).findings.empty());
}
TEST_F(InspectionTest, ModerateShadowFailsInsteadOfClaimingClean) {
  cv::rectangle(rgb, {156, 116}, {160, 124}, cv::Scalar(100, 100, 100), -1);
  EXPECT_THROW(dp::inspect(rgb, depth, camera, teeth), std::runtime_error);
}
TEST_F(InspectionTest, MissingDepthAtInkCanUseNeighbouringMeasuredPlane) {
  cv::rectangle(rgb, {158, 118}, {162, 122}, cv::Scalar(10, 10, 10), -1);
  cv::rectangle(depth, {158, 118}, {162, 122}, cv::Scalar(0), -1);
  auto result = dp::inspect(rgb, depth, camera, teeth);
  ASSERT_EQ(result.findings.size(), 1u);
  EXPECT_NEAR(result.findings[0].point[2], .3, .0001);
}
TEST_F(InspectionTest, BackgroundDepthAndMisregistrationCannotClaimClean) {
  depth.setTo(.35);
  EXPECT_THROW(dp::inspect(rgb, depth, camera, teeth), std::runtime_error);
  EXPECT_THROW(dp::inspect(rgb, depth.rowRange(0, 200), camera, teeth), std::runtime_error);
  teeth[0].camera_from_tooth.translation[0] = .2;
  EXPECT_THROW(dp::inspect(rgb, depth, camera, teeth), std::runtime_error);
}
TEST_F(InspectionTest, ContradictoryInkDepthFails) {
  cv::rectangle(rgb, {158, 118}, {162, 122}, cv::Scalar(10, 10, 10), -1);
  depth.at<float>(120, 160) = .35;
  EXPECT_THROW(dp::inspect(rgb, depth, camera, teeth), std::runtime_error);
}

TEST_F(InspectionTest, DepthFailurePreservesCrownOverlayAndExplainsMismatch) {
  cv::Mat overlay;
  depth.setTo(.35);
  try {
    dp::inspect(rgb, depth, camera, teeth, {}, &overlay);
    FAIL() << "Background depth must fail inspection";
  } catch (const std::runtime_error &error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("valid "), std::string::npos);
    EXPECT_NE(message.find("on crown 0"), std::string::npos);
    EXPECT_NE(message.find("offset -50.0 mm"), std::string::npos);
  }
  EXPECT_EQ(overlay.size(), rgb.size());
  EXPECT_GT(cv::norm(overlay, rgb, cv::NORM_L1), 0);
}

TEST(Localisation, RotatedMarkersRecoverPoseAndWrongLayoutFails) {
  dp::Camera camera{{1000, 0, 640, 0, 1000, 480, 0, 0, 1},
                    cv::Mat::zeros(5, 1, CV_64F), 1280, 960};
  dp::Transform truth{{1, 0, 0, 0, -1, 0, 0, 0, -1}, {.02, -.01, .5}};
  std::vector<dp::Marker> layout;
  cv::Mat image(960, 1280, CV_8UC3, cv::Scalar(220, 220, 220));
  auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_ARUCO_ORIGINAL);
  for (int i = 0; i < 4; ++i) {
    dp::Transform pose;
    pose.translation = {(i < 2 ? 1 : -1) * .0465, (i % 2 ? -1 : 1) * .06835, 0};
    if (i >= 2)
      pose.rotation = {0, -1, 0, 1, 0, 0, 0, 0, 1};
    layout.push_back({i, pose});
    cv::Mat marker;
    cv::aruco::drawMarker(dictionary, i, 200, marker);
    std::vector<cv::Point3d> points;
    for (const auto &p : std::vector<cv::Vec3d>{{-.028,.028,0},{.028,.028,0},{.028,-.028,0},{-.028,-.028,0}}) {
      auto q = (truth*pose).point(p);
      points.emplace_back(q[0],q[1],q[2]);
    }
    std::vector<cv::Point2d> projected;
    cv::projectPoints(points, cv::Vec3d(), cv::Vec3d(), camera.k, camera.distortion, projected);
    std::vector<cv::Point2f> destination;
    for (auto p : projected) destination.emplace_back(p.x,p.y);
    auto homography = cv::getPerspectiveTransform(std::vector<cv::Point2f>{{0,0},{199,0},{199,199},{0,199}}, destination);
    cv::Mat warped, colour;
    cv::warpPerspective(marker, warped, homography, image.size(), cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(255));
    cv::cvtColor(warped, colour, cv::COLOR_GRAY2BGR);
    cv::min(image, colour, image);
  }
  cv::Mat overlay;
  auto estimate = dp::localise(image, camera, layout, .056, 3, 3, &overlay);
  EXPECT_EQ(overlay.size(), image.size());
  EXPECT_GT(cv::norm(overlay, image, cv::NORM_L1), 0);
  EXPECT_EQ(estimate.markers, 4);
  EXPECT_LT(cv::norm(estimate.camera_from_jaw.translation-truth.translation), .003);
  EXPECT_LT(cv::norm(cv::Mat(estimate.camera_from_jaw.rotation-truth.rotation)), .02);
  auto reversed = dp::localise(image, camera, layout, .056, 3, 3, nullptr, CV_PI);
  const cv::Matx33d half_turn{-1, 0, 0, 0, -1, 0, 0, 0, 1};
  EXPECT_LT(cv::norm(reversed.camera_from_jaw.translation-estimate.camera_from_jaw.translation), 1e-8);
  EXPECT_LT(cv::norm(cv::Mat(reversed.camera_from_jaw.rotation-estimate.camera_from_jaw.rotation*half_turn)), 1e-8);
  EXPECT_NEAR(reversed.reprojection_px, estimate.reprojection_px, 1e-8);
  // Increasing image sampling with matching intrinsics must preserve pose and
  // the same angular reprojection gate (twice as many pixels at twice the focal length).
  cv::Mat larger;cv::resize(image,larger,cv::Size(),2.,2.,cv::INTER_LINEAR);
  auto larger_camera=camera;larger_camera.width*=2;larger_camera.height*=2;
  larger_camera.k(0,0)*=2;larger_camera.k(1,1)*=2;
  larger_camera.k(0,2)*=2;larger_camera.k(1,2)*=2;
  auto larger_pose=dp::localise(larger,larger_camera,layout,.056,3,6.);
  EXPECT_LT(cv::norm(larger_pose.camera_from_jaw.translation-truth.translation),.003);
  dp::Transform base_from_jaw;
  base_from_jaw.translation={.54,-.01,0};
  const auto base_from_camera=base_from_jaw*truth.inverse();
  auto grounded=dp::localise(image,camera,layout,.056,3,3,nullptr,0.,&base_from_camera,0.);
  const auto grounded_base=base_from_camera*grounded.camera_from_jaw;
  EXPECT_NEAR(grounded_base.translation[2],0.,1e-12);
  EXPECT_NEAR(grounded_base.rotation(2,2),1.,1e-12);
  EXPECT_LT(cv::norm(grounded_base.translation-base_from_jaw.translation),.001);
  // Registered marker depth must independently agree with the known table.
  cv::Mat registered_depth(image.size(),CV_32FC1,cv::Scalar(.5));
  auto supported=dp::localise(image,camera,layout,.056,3,3,nullptr,0.,
      &base_from_camera,0.,&registered_depth,.01);
  EXPECT_EQ(supported.depth_support_markers,4);
  registered_depth.setTo(.53);
  EXPECT_THROW(dp::localise(image,camera,layout,.056,3,3,nullptr,0.,
      &base_from_camera,0.,&registered_depth,.01),std::runtime_error);
  registered_depth.setTo(0.);
  EXPECT_THROW(dp::localise(image,camera,layout,.056,3,3,nullptr,0.,
      &base_from_camera,0.,&registered_depth,.01),std::runtime_error);
  registered_depth.setTo(.5);
  auto wrong_camera=base_from_camera;wrong_camera.translation[2]+=.03;
  EXPECT_THROW(dp::localise(image,camera,layout,.056,3,3,nullptr,0.,
      &wrong_camera,0.,&registered_depth,.01),std::runtime_error);
  layout[0].jaw_from_marker.translation[0] += .02;
  EXPECT_THROW(dp::localise(larger,larger_camera,layout,.056,3,6.),std::runtime_error);
  EXPECT_THROW(dp::localise(image,camera,layout,.056,3,3,nullptr,0.,&base_from_camera,0.),std::runtime_error);
  EXPECT_THROW(dp::localise(image, camera, layout, .056, 3, 3, &overlay), std::runtime_error);
  EXPECT_GT(cv::norm(overlay, image, cv::NORM_L1), 0); // Decoded IDs remain visible on a bad layout.
  image.setTo(255);
  EXPECT_THROW(dp::localise(image, camera, layout, .056, 3, 3), std::runtime_error);
}
