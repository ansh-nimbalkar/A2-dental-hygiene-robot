#include "dental_perception/vision.hpp"
#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace dp=dental_perception;
class JawEdgesTest: public ::testing::Test {
protected:
  dp::Camera cam{{900,0,480,0,900,360,0,0,1},cv::Mat::zeros(5,1,CV_64F),960,720};
  dp::Transform base{{1,0,0,0,-1,0,0,0,-1},{.5,.1,.60}},jaw;
  cv::Mat image=cv::Mat(720,960,CV_8UC3),depth=cv::Mat(720,960,CV_32F),overlay;
  cv::Scalar orange{93,89,144},green{138,144,13},plastic{212,177,76};
  void rectangle(double x0,double x1,double y0,double y1,cv::Scalar colour,bool paint_depth=false) {
    const auto camera=base.inverse()*jaw;cv::Vec3d rv;cv::Rodrigues(camera.rotation,rv);
    std::vector<cv::Point3d> points{{x0,y0,.005},{x1,y0,.005},{x1,y1,.005},{x0,y1,.005}};
    std::vector<cv::Point2d> pixels;cv::projectPoints(points,rv,camera.translation,cam.k,cam.distortion,pixels);
    std::vector<cv::Point> polygon(pixels.begin(),pixels.end());cv::fillConvexPoly(image,polygon,colour);
    if(paint_depth) {
      cv::Mat mask=cv::Mat::zeros(depth.size(),CV_8U);cv::fillConvexPoly(mask,polygon,255);
      std::vector<cv::Point2f> input,rays;
      for(int y=0;y<mask.rows;++y)for(int x=0;x<mask.cols;++x)if(mask.at<uchar>(y,x))input.emplace_back(x,y);
      cv::undistortPoints(input,rays,cam.k,cam.distortion);
      for(size_t i=0;i<input.size();++i) {
        const auto dir=base.rotation*cv::Vec3d(rays[i].x,rays[i].y,1);
        depth.at<float>(cvRound(input[i].y),cvRound(input[i].x))=(jaw.translation[2]+.005-base.translation[2])/dir[2];
      }
    }
  }
  void render(double yaw=.7,int omit=-1,bool key=true,double strip=.005,double inset=0.,cv::Point2d centre={.45,.13}) {
    image.setTo(cv::Scalar(109,118,132));depth.setTo(0);
    jaw={{cos(yaw),-sin(yaw),0,sin(yaw),cos(yaw),0,0,0,1},{centre.x,centre.y,0}};
    rectangle(-.094,.094,-.02685,.02685,plastic,true);
    const double a=-.094+inset,b=.094-inset,c=-.02685+inset,d=.02685-inset;
    const std::vector<cv::Vec4d> strips{{a,a+strip,c,d},{a,b,c,c+strip},{b-strip,b,c,d},{a,b,d-strip,d}};
    for(int i=0;i<4;++i)if(i!=omit)rectangle(strips[i][0],strips[i][1],strips[i][2],strips[i][3],orange);
    if(key){rectangle(a,a+.015,d-strip,d,green);rectangle(a,a+strip,d-.015,d,green);}
  }
  dp::JawEstimate solve(){return dp::localise_jaw_edges(image,depth,cam,base,0.,{},overlay);}
  void accurate() {
    const auto e=solve();const auto pose=base*e.camera_from_jaw;
    EXPECT_LT(cv::norm(pose.translation-jaw.translation),.002);
    EXPECT_LT(cv::norm(pose.rotation-jaw.rotation),.04);
    EXPECT_GE(e.markers,3);EXPECT_NEAR(pose.translation[2],0.,1e-9);
  }
};
TEST_F(JawEdgesTest, RotatedOffCentreAndDimmedViews) {
  for(double yaw:{0.,.7,-1.5,2.4,3.14})for(double brightness:{.65,1.}) {
    render(yaw);image*=brightness;accurate();
  }
}
TEST_F(JawEdgesTest, HandCutWidthsAndSmallOuterInset) {
  for(double w:{.004,.005,.006})for(double inset:{0.,.0008}){render(.7,-1,true,w,inset);accurate();}
}
TEST_F(JawEdgesTest, AnySingleOccludedEdgeRetainsMeasuredPose) {
  for(int edge=0;edge<4;++edge){render(.7,edge);accurate();EXPECT_EQ(solve().markers,3);}
}
TEST_F(JawEdgesTest, BlurAndGlareGapsRemainTolerable) {
  render();
  for(int y=0;y<image.rows;++y)for(int x=0;x<image.cols;++x)
    if(x%41==0 && image.at<cv::Vec3b>(y,x)==cv::Vec3b(93,89,144))image.at<cv::Vec3b>(y,x)={212,177,176};
  cv::GaussianBlur(image,image,{3,3},.7);accurate();
}
TEST_F(JawEdgesTest, DistortionAndTiltPreserveCalibrationAndPose) {
  const double a=.12;base.rotation={cos(a),0,-sin(a),0,-1,0,-sin(a),0,-cos(a)};
  cam.distortion=(cv::Mat_<double>(1,5)<<.06,-.03,.001,-.002,0);
  render(-1.2);const auto k=cam.k;const auto transform=base;accurate();
  EXPECT_EQ(cv::norm(cam.k-k),0);EXPECT_EQ(cv::norm(base.rotation-transform.rotation),0);
}
TEST_F(JawEdgesTest, OverviewSparseDepthDoesNotEraseRgbPoseButCannotAuthoriseInspection) {
  render();depth.setTo(0);accurate();EXPECT_FALSE(solve().inspection_ready);
  base.translation[2]=.40;render();depth.setTo(0);accurate();EXPECT_FALSE(solve().inspection_ready);
}
TEST_F(JawEdgesTest, CloseDepthBiasIsDiagnosticAndDoesNotFloatJaw) {
  base.translation[2]=.40;render();depth-=.006;accurate();
  const auto e=solve();EXPECT_TRUE(e.inspection_ready);EXPECT_GE(e.depth_support_markers,3);
  EXPECT_NEAR(e.depth_bias_m,.006,.0001);
}
TEST_F(JawEdgesTest, RgbCadModeNeedsNoDepthButRetainsMeasuredColourGeometry) {
  base.translation[2]=.40;render();
  const auto result=dp::localise_jaw_edges(image,{},cam,base,0.,{},overlay,false);
  EXPECT_TRUE(result.inspection_ready);EXPECT_EQ(result.depth_support_markers,0);
  EXPECT_LT(cv::norm((base*result.camera_from_jaw).translation-jaw.translation),.002);
  depth.setTo(.8);
  const auto contradictory=dp::localise_jaw_edges(image,depth,cam,base,0.,{},overlay,false);
  EXPECT_TRUE(contradictory.inspection_ready);
  render(.7,-1,false);
  EXPECT_THROW(dp::localise_jaw_edges(image,{},cam,base,0.,{},overlay,false),dp::MarkersNotVisible);
}
TEST_F(JawEdgesTest, OneBadReferenceDoesNotBlockCloseValidation) {
  base.translation[2]=.40;render();
  const auto p=(base.inverse()*jaw).point({-.075,0,.005});
  const cv::Point pixel(cvRound(p[0]/p[2]*900+480),cvRound(p[1]/p[2]*900+360));
  cv::circle(depth,pixel,6,cv::Scalar(p[2]-.025),-1);
  accurate();EXPECT_TRUE(solve().inspection_ready);EXPECT_EQ(solve().depth_support_markers,3);
}
TEST_F(JawEdgesTest, CoherentWrongHeightIsRejected) {
  render();depth-=.040;EXPECT_THROW(solve(),std::runtime_error);
  base.translation[2]=.40;render();depth-=.020;EXPECT_THROW(solve(),std::runtime_error);
}
TEST_F(JawEdgesTest, MissingKeyAndTwoMissingEdgesCannotInventPose) {
  render(.7,-1,false);EXPECT_THROW(solve(),std::runtime_error);
  render(0.,0);rectangle(-.094,.094,-.02685,-.02185,plastic);EXPECT_THROW(solve(),std::runtime_error);
}
TEST_F(JawEdgesTest, BrownInteriorAndWrongDimensionsAreRejected) {
  render();rectangle(-.088,.088,-.02085,.02085,{109,118,132});EXPECT_THROW(solve(),std::runtime_error);
  render();rectangle(.089,.094,-.02685,.02685,plastic);rectangle(.100,.105,-.02685,.02685,orange);
  EXPECT_THROW(solve(),std::runtime_error);
}
TEST_F(JawEdgesTest, LocatingTabGapsDoNotPreventAcquisition) {
  render(0.);
  rectangle(-.022,.022,.02185,.02685,plastic);
  rectangle(-.006,.006,-.02685,-.02185,plastic);
  accurate();
}
TEST_F(JawEdgesTest, RackPatternCannotBeMistakenForJaw) {
  render();
  // Swap the perimeter/key colours, as on the rack. Do not alter dimensions.
  cv::Mat orange_mask,green_mask;
  cv::inRange(image,orange,orange,orange_mask);cv::inRange(image,green,green,green_mask);
  image.setTo(green,orange_mask);image.setTo(orange,green_mask);
  EXPECT_THROW(solve(),std::runtime_error);
}
TEST_F(JawEdgesTest, TwoKeyedJawOutlinesRemainAmbiguous) {
  render(0.,-1,true,.005,0.,{.32,.10});auto first=image.clone(),first_depth=depth.clone();
  render(.5,-1,true,.005,0.,{.64,.10});
  cv::Mat background;cv::inRange(image,cv::Scalar(109,118,132),cv::Scalar(109,118,132),background);
  first.copyTo(image,background);first_depth.copyTo(depth,background);
  EXPECT_THROW(solve(),std::runtime_error);
}
