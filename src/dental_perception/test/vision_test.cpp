#include "dental_perception/vision.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <cmath>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <fstream>
#include <sstream>
#include <cstdlib>
#include <map>

namespace dp = dental_perception;
namespace {
std::vector<std::vector<std::string>> tape_samples() {
  std::ifstream stream(DENTAL_TAPE_SAMPLES);
  if(!stream)throw std::runtime_error("Missing shared tape-colour fixture");
  std::string line;std::getline(stream,line);
  std::vector<std::vector<std::string>> rows;
  while(std::getline(stream,line)) {
    if(!line.empty() && line.back()=='\r')line.pop_back();
    std::stringstream record(line);std::string field;std::vector<std::string> row;
    while(std::getline(record,field,','))row.push_back(field);
    if(row.size()!=8)throw std::runtime_error("Invalid shared tape-colour fixture");
    rows.push_back(row);
  }
  return rows;
}
}
TEST(TapeColourMask, SharedLabelledCameraColoursAndBackgrounds) {
  const dp::TapeColours colours;
  for(const auto &row:tape_samples()) {
    SCOPED_TRACE(row[0]);
    cv::Mat image(15,15,CV_8UC3,cv::Scalar(std::stoi(row[4]),std::stoi(row[5]),std::stoi(row[6])));
    EXPECT_EQ(dp::tape_colour_mask(image,colours.green_low,colours.green_high,true).at<uchar>(7,7)>0,row[7]=="green");
    EXPECT_EQ(dp::tape_colour_mask(image,colours.orange_low,colours.orange_high,false).at<uchar>(7,7)>0,row[7]=="orange");
  }
}
TEST(TapeColourMask, RecordedPadsRemainCompleteAndSeparateFromPlastic) {
  const auto *directory=std::getenv("DENTAL_TAPE_IMAGE_DIR");
  if(!directory)GTEST_SKIP()<<"Set DENTAL_TAPE_IMAGE_DIR for external camera captures";
  const dp::TapeColours colours;
  std::map<std::string,std::vector<cv::Mat>> cached;
  for(const auto &row:tape_samples()) {
    if(row[1]=="synthetic")continue;
    SCOPED_TRACE(row[0]);
    if(!cached.count(row[1])) {
      const auto image=cv::imread(std::string(directory)+"/"+row[1]);ASSERT_FALSE(image.empty());
      auto green=dp::tape_colour_mask(image,colours.green_low,colours.green_high,true);
      auto orange=dp::tape_colour_mask(image,colours.orange_low,colours.orange_high,false);
      for(auto *mask:{&green,&orange}) {
        cv::morphologyEx(*mask,*mask,cv::MORPH_CLOSE,cv::getStructuringElement(cv::MORPH_RECT,{5,5}));
        cv::morphologyEx(*mask,*mask,cv::MORPH_OPEN,cv::Mat());
      }
      cached[row[1]]={green,orange};
    }
    const cv::Point p(std::stoi(row[2]),std::stoi(row[3]));
    for(int i=0;i<2;++i) {
      const auto &mask=cached[row[1]][i];const bool expected=row[7]==(i==0?"green":"orange");
      const auto coverage=cv::countNonZero(mask(cv::Rect(p.x-4,p.y-4,9,9)))/81.;
      if(expected) {
        EXPECT_GE(coverage,.9);
        cv::Mat labels,stats,centroids;cv::connectedComponentsWithStats(mask,labels,stats,centroids);
        const int component=labels.at<int>(p);ASSERT_GT(component,0);
        EXPECT_LT(std::max(stats.at<int>(component,cv::CC_STAT_WIDTH),stats.at<int>(component,cv::CC_STAT_HEIGHT)),70);
      } else EXPECT_LE(coverage,.05);
    }
  }
}
class InspectionTest : public ::testing::Test {
protected:
  dp::Camera camera{{600, 0, 160, 0, 600, 120, 0, 0, 1},
                    cv::Mat::zeros(5, 1, CV_64F), 320, 240};
  cv::Mat rgb = cv::Mat(240, 320, CV_8UC3, cv::Scalar(240, 240, 240));
  cv::Mat depth = cv::Mat(240, 320, CV_32F, cv::Scalar(.3));
  std::vector<dp::Tooth> teeth{{"tooth_01", {{1, 0, 0, 0, -1, 0, 0, 0, -1}, {0, 0, .3}}}};
  dp::Transform jaw{{1,0,0,0,-1,0,0,0,-1},{0,0,.326}};
  void measured_base(double bias=0.) {
    depth.setTo(.321-bias);
    cv::rectangle(depth,{145,105},{175,135},cv::Scalar(.3-bias),-1);
  }
};
TEST_F(InspectionTest, CleanNeedsValidSurfaceDepth) {
  EXPECT_TRUE(dp::inspect(rgb, depth, camera, teeth).findings.empty());
  depth.setTo(0);
  EXPECT_THROW(dp::inspect(rgb, depth, camera, teeth), std::runtime_error);
}
TEST_F(InspectionTest, RgbCadModeIgnoresMissingContradictoryAndUnstableDepth) {
  dp::Settings settings;settings.depth_verification=false;
  cv::rectangle(rgb,{158,118},{162,122},cv::Scalar(10,10,10),-1);
  for(const auto &surface:{cv::Mat(),cv::Mat(depth.size(),CV_32F,cv::Scalar(.6)),depth}){
    const auto found=dp::inspect(rgb,surface,camera,teeth,settings,nullptr,&jaw);
    ASSERT_EQ(found.findings.size(),1u);EXPECT_EQ(found.findings[0].tooth_id,"tooth_01");
    EXPECT_NEAR(found.findings[0].point[2],.3,1e-9);
    EXPECT_EQ(found.target_depth_teeth,0);
  }
}
TEST_F(InspectionTest, RgbCadModeRetainsRgbAmbiguityAndFieldOfViewChecks) {
  dp::Settings settings;settings.depth_verification=false;
  EXPECT_TRUE(dp::inspect(rgb,{},camera,teeth,settings).findings.empty());
  cv::rectangle(rgb,{156,116},{160,124},cv::Scalar(100,100,100),-1);
  EXPECT_THROW(dp::inspect(rgb,{},camera,teeth,settings),std::runtime_error);
  teeth[0].camera_from_tooth.translation[0]=1.;
  EXPECT_THROW(dp::inspect(rgb,{},camera,teeth,settings),std::runtime_error);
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
    EXPECT_NE(message.find("offset -50.000 mm"), std::string::npos);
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

TEST(Localisation, OverviewCornersAndRotationsRecoverKnownJaw) {
  dp::Camera camera{{900,0,640,0,900,360,0,0,1},cv::Mat::zeros(5,1,CV_64F),1280,720};
  std::vector<dp::Marker> layout;
  for(int i=0;i<4;++i) {
    dp::Transform marker;marker.translation={(i<2?1:-1)*.0465,(i%2?-1:1)*.06835,.003};
    marker.rotation={-1,0,0,0,-1,0,0,0,1};layout.push_back({i,marker});
  }
  const auto dictionary=cv::aruco::getPredefinedDictionary(cv::aruco::DICT_ARUCO_ORIGINAL);
  for(const auto &offset:std::vector<cv::Vec2d>{{0,0},{-.18,-.14},{.18,-.14},{-.18,.14},{.18,.14}}) {
    for(double yaw:{-.35,.35}) {
      dp::Transform truth{{cos(yaw),sin(yaw),0,sin(yaw),-cos(yaw),0,0,0,-1},{offset[0],offset[1],.69}};
      cv::Mat image(720,1280,CV_8UC3,cv::Scalar(220,220,220));
      for(const auto &marker:layout) {
        cv::Mat tile;cv::aruco::drawMarker(dictionary,marker.id,200,tile);
        std::vector<cv::Point3d> points;
        for(const auto &p:std::vector<cv::Vec3d>{{-.028,.028,0},{.028,.028,0},{.028,-.028,0},{-.028,-.028,0}}) {
          auto v=(truth*marker.jaw_from_marker).point(p);points.emplace_back(v[0],v[1],v[2]);
        }
        std::vector<cv::Point2d> projected;cv::projectPoints(points,cv::Vec3d(),cv::Vec3d(),camera.k,camera.distortion,projected);
        std::vector<cv::Point2f> pixels;for(const auto &p:projected)pixels.emplace_back(p.x,p.y);
        auto h=cv::getPerspectiveTransform(std::vector<cv::Point2f>{{0,0},{199,0},{199,199},{0,199}},pixels);
        cv::Mat warped,colour;cv::warpPerspective(tile,warped,h,image.size(),cv::INTER_NEAREST,cv::BORDER_CONSTANT,cv::Scalar(255));
        cv::cvtColor(warped,colour,cv::COLOR_GRAY2BGR);cv::min(image,colour,image);
      }
      dp::Transform base_from_jaw;base_from_jaw.translation={.54,-.01,0};
      auto base_from_camera=base_from_jaw*truth.inverse();
      cv::Mat depth(image.size(),CV_32FC1,cv::Scalar(.687));
      auto result=dp::localise(image,camera,layout,.056,3,6.,nullptr,0.,&base_from_camera,0.,&depth,.01);
      ASSERT_EQ(result.markers,4);EXPECT_EQ(result.depth_support_markers,4);
      auto measured=base_from_camera*result.camera_from_jaw;
      EXPECT_LT(cv::norm(measured.translation-base_from_jaw.translation),.0015);
      auto incorrect=base_from_camera;incorrect.translation[2]+=.03;
      EXPECT_THROW(dp::localise(image,camera,layout,.056,3,6.,nullptr,0.,&incorrect,0.,&depth,.01),std::runtime_error);
    }
  }
}

TEST_F(InspectionTest, MedianRemovesIsolatedDepthOutlierPreservesInk) {
  cv::rectangle(rgb,{158,118},{162,122},cv::Scalar(10,10,10),-1);
  auto outlier=depth.clone();outlier.setTo(.35);
  auto bright=rgb.clone();bright.setTo(cv::Scalar(240,240,240));
  const auto fused=dp::median_rgbd({rgb,bright,rgb},{depth,outlier,depth});
  EXPECT_EQ(cv::norm(fused.first,rgb,cv::NORM_INF),0.);
  auto result=dp::inspect(fused.first,fused.second,camera,teeth);
  ASSERT_EQ(result.findings.size(),1u);EXPECT_NEAR(result.findings[0].point[2],.3,.0001);
}
TEST_F(InspectionTest, MedianDoesNotHidePersistentSurfaceBias) {
  depth.setTo(.306);
  const auto fused=dp::median_rgbd({rgb,rgb,rgb},{depth,depth,depth});
  EXPECT_THROW(dp::inspect(fused.first,fused.second,camera,teeth),std::runtime_error);
}
TEST_F(InspectionTest, MedianNeedsTwoAgreeingValidDepths) {
  auto missing=depth.clone();missing.setTo(0);
  auto other=depth.clone();other.setTo(.35);
  auto fused=dp::median_rgbd({rgb,rgb,rgb},{missing,missing,depth});
  EXPECT_EQ(cv::countNonZero(fused.second),0);
  fused=dp::median_rgbd({rgb,rgb,rgb},{missing,depth,other});
  EXPECT_EQ(cv::countNonZero(fused.second),0);
  fused=dp::median_rgbd({rgb,rgb,rgb},{missing,depth,depth});
  EXPECT_NEAR(fused.second.at<float>(120,160),.3,1e-6);
}

TEST_F(InspectionTest, FragmentedBlackCoreGrowsOneStainInsteadOfClaimingClean) {
  cv::rectangle(rgb,{157,117},{163,123},cv::Scalar(110,110,110),-1);
  for(const cv::Point p:std::vector<cv::Point>{{158,118},{161,118},{158,121}})
    rgb.at<cv::Vec3b>(p)={10,10,10};
  const auto result=dp::inspect(rgb,depth,camera,teeth);
  ASSERT_EQ(result.findings.size(),1u);
  EXPECT_EQ(result.findings[0].tooth_id,"tooth_01");
  EXPECT_NEAR(result.findings[0].point[2],.3,.0001);
}
TEST_F(InspectionTest, BiasedInkDepthDoesNotMoveTheWhiteCrownPlane) {
  cv::rectangle(rgb,{156,116},{164,124},cv::Scalar(10,10,10),-1);
  cv::rectangle(depth,{156,116},{164,124},cv::Scalar(.2965),-1);
  const auto result=dp::inspect(rgb,depth,camera,teeth);
  ASSERT_EQ(result.findings.size(),1u);
  EXPECT_NEAR(result.findings[0].point[2],.3,.0001);
}
TEST_F(InspectionTest, InkWithMissingDepthUsesSufficientWhiteRimSupport) {
  cv::rectangle(rgb,{155,115},{164,124},cv::Scalar(10,10,10),-1);
  cv::rectangle(depth,{155,115},{164,125},cv::Scalar(0),-1);
  const auto result=dp::inspect(rgb,depth,camera,teeth);
  ASSERT_EQ(result.findings.size(),1u);
  EXPECT_NEAR(result.findings[0].point[2],.3,.0001);
}
TEST_F(InspectionTest, SmallUncertainGrayRegionCannotClaimClean) {
  cv::rectangle(rgb,{159,119},{161,121},cv::Scalar(110,110,110),-1);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth),std::runtime_error);
}
TEST_F(InspectionTest, QuantizedDepthAtMadBoundaryIsStableButLargerSpreadFails) {
  for(int y=0;y<depth.rows;++y)for(int x=0;x<depth.cols;++x)
    depth.at<float>(y,x)=.3f+(x%3-1)*.002f;
  EXPECT_TRUE(dp::inspect(rgb,depth,camera,teeth).findings.empty());
  for(int y=0;y<depth.rows;++y)for(int x=0;x<depth.cols;++x)
    depth.at<float>(y,x)=.3f+(x%3-1)*.003f;
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth),std::runtime_error);
}

TEST_F(InspectionTest, RoiCoordinatesPreserveOffCentreMeasuredTarget) {
  teeth[0].camera_from_tooth.translation[0]=.03;
  cv::rectangle(rgb,{218,118},{222,122},cv::Scalar(10,10,10),-1);
  const auto result=dp::inspect(rgb,depth,camera,teeth);
  ASSERT_EQ(result.findings.size(),1u);
  EXPECT_LT(cv::norm(result.findings[0].point-cv::Vec3d(.03,0,.3)),.0005);
}

TEST_F(InspectionTest, HeavilyMarkedSingleToothKeepsItsWhiteReference) {
  cv::rectangle(rgb,{155,115},{165,125},cv::Scalar(110,110,110),-1);
  for(int y=119;y<=125;++y)rgb.at<cv::Vec3b>(y,165)={240,240,240};
  for(const cv::Point p:std::vector<cv::Point>{{158,118},{161,118},{158,121}})
    rgb.at<cv::Vec3b>(p)={60,60,60};
  const auto result=dp::inspect(rgb,depth,camera,teeth);
  ASSERT_EQ(result.findings.size(),1u);
  EXPECT_EQ(result.findings[0].tooth_id,"tooth_01");
}

TEST_F(InspectionTest, SparseCloudUsesCalibratedDepthWithoutRgbAndOmitsInvalidRanges) {
  depth.at<float>(0,0)=0.;depth.at<float>(0,80)=std::numeric_limits<float>::quiet_NaN();
  std::vector<cv::Point> pixels;
  const auto points=dp::depth_cloud_points(depth,camera,80,&pixels);
  ASSERT_EQ(points.size(),10u);
  ASSERT_EQ(pixels.size(),points.size());EXPECT_EQ(pixels.front(),cv::Point(160,0));
  EXPECT_NEAR(points.front().x,0.,1e-6);
  EXPECT_NEAR(points.front().y,-.06,1e-6);
  EXPECT_NEAR(points.front().z,.3,1e-6);
  for(const auto &p:points){EXPECT_TRUE(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z));EXPECT_GT(p.z,0.);}
  EXPECT_THROW(dp::depth_cloud_points(depth,camera,0),std::runtime_error);
  depth.setTo(0);EXPECT_TRUE(dp::depth_cloud_points(depth,camera).empty());
}

TEST_F(InspectionTest, KnownBaseDatumCorrectsSharedBiasInBothDirections) {
  cv::rectangle(rgb,{158,118},{162,122},cv::Scalar(10,10,10),-1);
  for(double bias:{-.006,0.,.006}){
    measured_base(bias);
    const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
    EXPECT_EQ(result.depth_reference_patches,4);
    EXPECT_NEAR(result.depth_reference_bias_m,bias,1e-6);
    ASSERT_EQ(result.findings.size(),1u);
    EXPECT_LT(cv::norm(result.findings[0].point-cv::Vec3d(0,0,.3)),1e-6);
  }
}
TEST_F(InspectionTest, BaseDatumDoesNotHideIndependentCrownMisregistration) {
  measured_base(.006);
  cv::rectangle(rgb,{158,118},{162,122},cv::Scalar(10,10,10),-1);
  cv::rectangle(depth,{145,105},{175,135},cv::Scalar(.286),-1);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(InspectionTest, BaseDatumRequiresThreeIndependentStablePatches) {
  measured_base(.006);
  depth.colRange(250,320).setTo(0);
  EXPECT_EQ(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw).depth_reference_patches,3);
  depth.colRange(0,70).setTo(0);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(InspectionTest, ExcessiveBiasOrTwoInconsistentPatchesCannotAuthoriseInspection) {
  measured_base(.015);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  measured_base();depth.colRange(0,100).setTo(.315);
  const auto robust=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
  EXPECT_EQ(robust.depth_reference_patches,3);
  EXPECT_NEAR(robust.depth_reference_bias_m,0.,.0001);
  measured_base();depth.colRange(0,160).setTo(.315);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(InspectionTest, CleanVisibilityDoesNotRequireAContactAccurateDepthButStainsDo) {
  measured_base(.006);
  cv::rectangle(depth,{145,105},{175,135},cv::Scalar(.299),-1); // -5 mm relative to base datum.
  EXPECT_TRUE(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw).findings.empty());
  cv::rectangle(rgb,{158,118},{162,122},cv::Scalar(10,10,10),-1);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  rgb.setTo(cv::Scalar(240,240,240));
  cv::rectangle(depth,{145,105},{175,135},cv::Scalar(.303),-1); // The lower arch support is not a crown.
  EXPECT_TRUE(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw).findings.empty());
  cv::rectangle(rgb,{158,118},{162,122},cv::Scalar(10,10,10),-1);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(InspectionTest, ReferencedStainTargetsStayOnCadCrownAndRejectContradictoryInk) {
  measured_base(.006);
  cv::rectangle(rgb,{158,118},{162,122},cv::Scalar(10,10,10),-1);
  cv::rectangle(depth,{145,105},{175,135},cv::Scalar(.297),-1); // Valid residual -3 mm.
  const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
  ASSERT_EQ(result.findings.size(),1u);
  EXPECT_LT(cv::norm(result.findings[0].point-cv::Vec3d(0,0,.3)),1e-6);
  depth.at<float>(120,160)=.28;
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(InspectionTest, ProjectedQuantizedDepthAtFourMillimetreBoundaryDoesNotFlicker) {
  cv::rectangle(rgb,{158,118},{162,122},cv::Scalar(10,10,10),-1);
  for(double sign:{-1.,1.})for(double offset:{.004,.004004,.004006}){
    measured_base();cv::rectangle(depth,{145,105},{175,135},cv::Scalar(.3-sign*offset),-1);
    const auto raw=depth.clone();
    const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
    ASSERT_EQ(result.findings.size(),1u);
    EXPECT_LT(cv::norm(result.findings[0].point-cv::Vec3d(0,0,.3)),1e-6);
    EXPECT_EQ(cv::norm(raw,depth,cv::NORM_INF),0.);
  }
  for(double sign:{-1.,1.}){
    measured_base();cv::rectangle(depth,{145,105},{175,135},cv::Scalar(.3-sign*.004020),-1);
    EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  }
}
TEST_F(InspectionTest, TinyInkDepthBoundaryAllowanceStillRejectsActualContradictions) {
  measured_base();cv::rectangle(rgb,{158,118},{162,122},cv::Scalar(10,10,10),-1);
  depth.at<float>(120,160)=.3-.004006;
  EXPECT_EQ(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw).findings.size(),1u);
  depth.at<float>(120,160)=.3-.004020;
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(InspectionTest, SmallRaisedDarkBlemishDoesNotBiasTheMeasuredToothPlane) {
  cv::rectangle(rgb,{158,118},{162,122},cv::Scalar(10,10,10),-1);
  for(double height:{.001,.002,.003,.004}){
    measured_base(.006);
    cv::rectangle(depth,{158,118},{162,122},cv::Scalar(.294-height),-1);
    const auto raw=depth.clone();
    const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
    ASSERT_EQ(result.findings.size(),1u);
    EXPECT_NEAR(result.depth_reference_bias_m,.006,1e-6);
    EXPECT_NEAR(result.findings[0].point[2],.3,1e-6);
    EXPECT_EQ(cv::norm(raw,depth,cv::NORM_INF),0.);
  }
  // A raised contact surface is distinct from the CAD tooth surface: do not
  // silently authorise larger discrepancies without its physical dimensions.
  cv::rectangle(depth,{158,118},{162,122},cv::Scalar(.288),-1);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}

class CrownReferenceTest : public InspectionTest {
protected:
  void crowns(double base_bias=.006,double crown_bias=.002) {
    teeth.clear();depth.setTo(.321-base_bias);
    for(int i=0;i<6;++i){
      auto t=dp::Transform{{1,0,0,0,-1,0,0,0,-1},{-.04+i*.016,0,.3}};
      teeth.push_back({"tooth_"+std::to_string(i+1),t});
      const int x=cvRound(160+t.translation[0]*2000);
      cv::rectangle(depth,{x-7,113},{x+7,127},cv::Scalar(.3-crown_bias),-1);
    }
  }
  void last_depth(double z) {cv::rectangle(depth,{233,113},{247,127},cv::Scalar(z),-1);}
  void sparse_crowns(double z=.298) {
    for(int i=0;i<6;++i){
      const int centre=80+i*32;
      cv::rectangle(depth,{centre-7,113},{centre+7,127},cv::Scalar(0),-1);
      for(int dy:{-4,0,4})for(int dx:{-4,0,4})depth.at<float>(120+dy,centre+dx)=z;
    }
  }
};
TEST_F(CrownReferenceTest, IndependentBaseAndMajorityCrownsHandleDifferentialStereoBias) {
  for(double sign:{-1.,1.}){
    crowns(sign*.006,sign*.002);last_depth(.3+sign*.001);
    const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
    EXPECT_TRUE(result.findings.empty());
    EXPECT_EQ(result.depth_reference_patches,4);
    EXPECT_GE(result.crown_depth_reference_teeth,5);
    EXPECT_NEAR(result.depth_reference_bias_m,sign*.006,1e-6);
    EXPECT_NEAR(result.crown_depth_reference_bias_m,sign*.002,1e-6);
  }
}
TEST_F(CrownReferenceTest, FourCoherentBasePatchesUseMidpointRatherThanUpperDepthStep) {
  for(double sign:{-1.,1.})for(double inner_bias:{.0079,.0089}){
    crowns(sign*inner_bias,sign*.002);
    for(int x:{20,300})cv::rectangle(depth,{x-15,110},{x+15,130},cv::Scalar(.321-sign*.0069),-1);
    last_depth(.3-sign*.0008);
    cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
    const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
    EXPECT_EQ(result.depth_reference_patches,4);
    EXPECT_NEAR(result.depth_reference_bias_m,sign*(inner_bias+.0069)/2,1e-6);
    ASSERT_EQ(result.findings.size(),1u);
    EXPECT_LT(cv::norm(result.findings[0].point-cv::Vec3d(.04,0,.3)),.0001);
  }
}
TEST_F(CrownReferenceTest, MidpointCannotBridgeIncoherentPatchesOrValidateArchSupport) {
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  crowns(.011,.002);
  for(int x:{20,300})cv::rectangle(depth,{x-15,110},{x+15,130},cv::Scalar(.321-.0069),-1);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  crowns(.0089,.002);
  for(int x:{20,300})cv::rectangle(depth,{x-15,110},{x+15,130},cv::Scalar(.321-.0069),-1);
  last_depth(.3011); // 9 mm below the independently centred base-referenced top.
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(CrownReferenceTest, DenseSharedCrownsDoNotFlickerAcrossSixMillimetreBaseDifference) {
  // Lab failure: base datum 8.9 mm, dense crowns about 2 mm. Millimetre
  // quantisation moves their differential just either side of the 6 mm gate.
  for(double sign:{-1.,1.})for(double difference:{.0058,.006,.0062,.0069,.0071,.0074}){
    SCOPED_TRACE(difference*sign);
    crowns(sign*.0089,sign*(.0089-difference));
    cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
    const auto original=depth.clone();
    const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
    ASSERT_EQ(result.findings.size(),1u);
    EXPECT_EQ(result.findings[0].tooth_id,"tooth_6");
    EXPECT_EQ(result.crown_depth_reference_teeth,6);
    EXPECT_NEAR(result.depth_reference_bias_m,sign*.0089,1e-6);
    EXPECT_NEAR(result.crown_depth_reference_bias_m,sign*(.0089-difference),1e-6);
    EXPECT_LT(cv::norm(result.findings[0].point-cv::Vec3d(.04,0,.3)),.0001);
    EXPECT_EQ(cv::norm(original,depth,cv::NORM_INF),0.);
  }
}
TEST_F(CrownReferenceTest, ExtendedDenseConsensusStillRejectsLowerArchAndUnsupportedCrowns) {
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  for(double difference:{.0076,.008,.009}){
    crowns(.0089,.0089-difference);
    EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  }
  crowns(.0089,.0089);last_depth(.298); // One inconsistent tooth cannot establish a shared datum.
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  crowns(.0089,.002);sparse_crowns(); // The extra band requires dense, distributed measurements.
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  crowns(.0089,.002); // Three of six is not the required 60% majority.
  for(int i=3;i<6;++i){const int x=80+i*32;cv::rectangle(depth,{x-7,113},{x+7,127},cv::Scalar(.3001),-1);}
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(CrownReferenceTest, SharedCrownDatumKeepsTargetsOnCadAndRejectsMissingOrWrongSurfaces) {
  crowns();last_depth(.301);
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
  ASSERT_EQ(result.findings.size(),1u);
  EXPECT_LT(cv::norm(result.findings[0].point-cv::Vec3d(.04,0,.3)),.0001);
  last_depth(.310);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  last_depth(0.);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(CrownReferenceTest, ArchSupportCannotBecomeAConsensusCrownReference) {
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  crowns(.006,-.003); // All crown masks now see the support 9 mm below the base-corrected top.
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  crowns();
  for(int i=3;i<6;++i){ // Only three of six crowns remain credible; keep the base unchanged.
    const int x=80+i*32;
    cv::rectangle(depth,{x-7,113},{x+7,127},cv::Scalar(.303),-1);
  }
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(CrownReferenceTest, AReferenceNeedsIndependentBaseSupportAndSeparatedTeeth) {
  crowns();depth.colRange(0,70).setTo(0.);depth.colRange(250,320).setTo(0.);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  teeth.clear();depth.setTo(.315);
  for(int i=0;i<3;++i){
    teeth.push_back({"near_"+std::to_string(i),{{1,0,0,0,-1,0,0,0,-1},{-.006+i*.006,0,.3}}});
    const int x=148+i*12;
    cv::rectangle(depth,{x-5,115},{x+5,125},cv::Scalar(i==2?.301:.298),-1);
  }
  cv::rectangle(rgb,{171,119},{173,121},cv::Scalar(10,10,10),-1);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(CrownReferenceTest, CleanDepthHolesDoNotBlockRgbInspectionButTargetsNeedMeasuredSamples) {
  crowns();last_depth(0.);
  for(int y=118;y<=121;++y)for(int x=238;x<=240;++x)depth.at<float>(y,x)=.298;
  const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
  EXPECT_TRUE(result.findings.empty());EXPECT_GE(result.crown_depth_reference_teeth,5);
  EXPECT_EQ(result.rgb_only_teeth,6);
  EXPECT_TRUE(dp::inspect(rgb,depth,camera,{teeth.back()},{},nullptr,&jaw).findings.empty());
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  rgb.setTo(cv::Scalar(240,240,240));
  for(int y=118;y<=121;++y)for(int x=238;x<=240;++x)depth.at<float>(y,x)=.310;
  EXPECT_TRUE(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw).findings.empty());
  last_depth(0.);
  EXPECT_TRUE(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw).findings.empty());
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(CrownReferenceTest, DistributedSparseCrownsValidateStainWithoutInventingDepth) {
  crowns();sparse_crowns();
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  depth.at<float>(120,240)=0.;
  const auto raw=depth.clone();
  const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
  ASSERT_EQ(result.findings.size(),1u);
  EXPECT_EQ(result.crown_depth_reference_teeth,6);
  EXPECT_EQ(result.target_depth_teeth,1);
  EXPECT_NEAR(result.crown_depth_reference_bias_m,.002,1e-6);
  EXPECT_LT(cv::norm(result.findings[0].point-cv::Vec3d(.04,0,.3)),.0001);
  EXPECT_EQ(cv::norm(raw,depth,cv::NORM_INF),0.);
}
TEST_F(CrownReferenceTest, TargetDepthDoesNotRequireAreaCoverageOrSpatialHull) {
  crowns();sparse_crowns();
  for(int i=0;i<6;++i){
    const int x=80+i*32;
    cv::rectangle(depth,{x-7,113},{x+7,127},cv::Scalar(0),-1);
    for(int dx=-4;dx<=4;++dx)depth.at<float>(115,x+dx)=.298;
  }
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
  ASSERT_EQ(result.findings.size(),1u);
  EXPECT_EQ(result.target_depth_teeth,1);
  EXPECT_EQ(result.rgb_only_teeth,5);
  EXPECT_LT(cv::norm(result.findings[0].point-cv::Vec3d(.04,0,.3)),.0001);
}
TEST_F(CrownReferenceTest, ReferencedTargetUsesCadSurfaceWithoutRequiringDepthHullAtInk) {
  crowns();sparse_crowns();
  cv::rectangle(rgb,{244,124},{245,125},cv::Scalar(10,10,10),-1);
  depth.at<float>(124,244)=0.;
  const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
  ASSERT_EQ(result.findings.size(),1u);
  EXPECT_NEAR(result.findings[0].point[2],.3,1e-6);
  EXPECT_LE(std::abs(result.findings[0].point[0]-.04),.003);
}
TEST_F(CrownReferenceTest, SparseArchOrMissingToothCannotBorrowNeighbourDepth) {
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  crowns();sparse_crowns(.303);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  crowns();sparse_crowns();last_depth(0.);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(CrownReferenceTest, SingleArchSurfaceCannotPassUsingOtherCrownsDatum) {
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  crowns();last_depth(.303); // 9 mm below top relative to independent base datum.
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(CrownReferenceTest, SparseDepthDoesNotBypassTemporalStabilityOrInkContradiction) {
  crowns();sparse_crowns();
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  auto shifted=depth.clone(),other=depth.clone();
  shifted+=.020;other+=.040;
  const auto fused=dp::median_rgbd({rgb,rgb,rgb},{depth,shifted,other});
  EXPECT_THROW(dp::inspect(rgb,fused.second,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  depth.at<float>(120,240)=.280;
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}

TEST_F(CrownReferenceTest, UnrelatedCleanTeethWithMissingDepthDoNotBlockTarget) {
  crowns();
  for(int i=0;i<5;++i){
    const int x=80+i*32;
    cv::rectangle(depth,{x-7,113},{x+7,127},cv::Scalar(0),-1);
  }
  last_depth(0.);
  // Only nine returns along one edge of the target tooth; no shared crown datum.
  for(int x=236;x<=244;++x)depth.at<float>(115,x)=.294;
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  const auto original=depth.clone();
  const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
  ASSERT_EQ(result.findings.size(),1u);
  EXPECT_EQ(result.findings[0].tooth_id,"tooth_6");
  EXPECT_EQ(result.rgb_only_teeth,5);
  EXPECT_EQ(result.target_depth_teeth,1);
  EXPECT_EQ(result.crown_depth_reference_teeth,0);
  EXPECT_LT(cv::norm(result.findings[0].point-cv::Vec3d(.04,0,.3)),.0001);
  EXPECT_EQ(cv::norm(original,depth,cv::NORM_INF),0.);
}
TEST_F(CrownReferenceTest, AllCleanCrownsCanHaveDepthHolesButJawBaseMustRemainValidated) {
  crowns();
  for(int i=0;i<6;++i){
    const int x=80+i*32;
    cv::rectangle(depth,{x-7,113},{x+7,127},cv::Scalar(0),-1);
  }
  const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
  EXPECT_TRUE(result.findings.empty());
  EXPECT_EQ(result.rgb_only_teeth,6);
  EXPECT_EQ(result.target_depth_teeth,0);
  depth.setTo(0.);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(CrownReferenceTest, MissingDepthCannotTurnAnAmbiguousShadowIntoClean) {
  crowns();last_depth(0.);
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(110,110,110),-1);
  try{
    dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
    FAIL()<<"Ambiguous RGB must fail even when local depth is unavailable";
  }catch(const std::runtime_error &error){
    EXPECT_NE(std::string(error.what()).find("Shadow/illumination is ambiguous"),std::string::npos);
  }
}
TEST_F(CrownReferenceTest, MultipleBlemishedTeethEachRequireTheirOwnDepth) {
  crowns();
  for(int x:{80,240})cv::rectangle(rgb,{x-2,118},{x+2,122},cv::Scalar(10,10,10),-1);
  const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
  ASSERT_EQ(result.findings.size(),2u);
  EXPECT_EQ(result.findings[0].tooth_id,"tooth_1");
  EXPECT_EQ(result.findings[1].tooth_id,"tooth_6");
  EXPECT_EQ(result.target_depth_teeth,2);
  EXPECT_EQ(result.rgb_only_teeth,4);
  last_depth(0.);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
TEST_F(CrownReferenceTest, TargetCanAgreeWithBaseWhenNeighbourCrownsHaveDifferentStereoBias) {
  for(double sign:{-1.,1.})for(double target_bias:{.0069,.007,.008}){
    crowns(sign*.0089,sign*.0029);
    last_depth(.3-sign*target_bias);
    cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
    const auto result=dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw);
    ASSERT_EQ(result.findings.size(),1u);
    EXPECT_GE(result.crown_depth_reference_teeth,5);
    EXPECT_NEAR(result.crown_depth_reference_bias_m,sign*.0029,1e-6);
    EXPECT_LT(cv::norm(result.findings[0].point-cv::Vec3d(.04,0,.3)),.0001);
  }
}
TEST_F(CrownReferenceTest, AMinorityOfGoodDepthCannotHideWrongTargetSurface) {
  crowns();last_depth(.303); // Most returns see the 9 mm lower support.
  for(int x=236;x<=241;++x)depth.at<float>(115,x)=.294;
  cv::rectangle(rgb,{238,118},{242,122},cv::Scalar(10,10,10),-1);
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
  last_depth(0.);
  for(int x=236;x<=240;++x)depth.at<float>(115,x)=.294; // Five samples remain insufficient.
  EXPECT_THROW(dp::inspect(rgb,depth,camera,teeth,{},nullptr,&jaw),std::runtime_error);
}
