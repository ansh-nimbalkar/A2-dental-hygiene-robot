#include "dental_perception/vision.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace dental_perception {
namespace {
// Wide v12 plate, excluding the narrow locating tabs. Root stays on support.
constexpr double xmin=-.094, xmax=.094, ymin=-.02685, ymax=.02685, top=.005;
constexpr double width=.005, key_length=.015;
double quantile(std::vector<double> values,double fraction=.5) {
  const auto index=static_cast<size_t>((values.size()-1)*fraction);
  std::nth_element(values.begin(),values.begin()+index,values.end());
  return values[index];
}
struct EdgeSample { cv::Point2d world; int edge; };
struct Fit { Transform pose; double rms; int count; std::vector<EdgeSample> points; };
const std::array<int,4> axes{{0,1,0,1}};
const std::array<double,4> limits{{xmin,ymin,xmax,ymax}};

std::vector<cv::Point2d> project(const std::vector<cv::Point2d> &world,double z,
                                const Camera &cam,const Transform &base) {
  std::vector<cv::Point3d> points;
  for(const auto &p:world)points.emplace_back(p.x,p.y,z);
  const auto camera=base.inverse();cv::Vec3d rv;cv::Rodrigues(camera.rotation,rv);
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(points,rv,camera.translation,cam.k,cam.distortion,pixels);
  return pixels;
}
std::vector<cv::Point2f> on_plane(const std::vector<cv::Point> &pixels,double z,
                                 const Camera &cam,const Transform &base) {
  std::vector<cv::Point2f> input(pixels.begin(),pixels.end()),rays,points;
  cv::undistortPoints(input,rays,cam.k,cam.distortion);
  for(const auto &ray:rays) {
    const auto direction=base.rotation*cv::Vec3d(ray.x,ray.y,1);
    if(direction[2]>=-.1) return {};
    const auto p=base.translation+direction*((z-base.translation[2])/direction[2]);
    points.emplace_back(p[0],p[1]);
  }
  return points;
}
cv::Point2d local(const Transform &pose,const cv::Point2d &point) {
  const auto q=pose.inverse().point({point.x,point.y,pose.translation[2]});
  return {q[0],q[1]};
}
cv::Point2d world(const Transform &pose,const cv::Point2d &point) {
  const auto q=pose.point({point.x,point.y,0});return {q[0],q[1]};
}
std::vector<EdgeSample> samples(const std::vector<cv::Point2d> &points,const Transform &seed,int &count) {
  std::vector<EdgeSample> result;count=0;
  for(int edge=0;edge<4;++edge) {
    const int axis=axes[edge],along=1-axis;
    const double low=(along==0?xmin:ymin)+.006,high=(along==0?xmax:ymax)-.006;
    std::array<std::vector<cv::Point2d>,12> bins;
    for(const auto &p:points) {
      const auto q=local(seed,p);const double a=axis==0?q.x:q.y,b=along==0?q.x:q.y;
      if(std::abs(a-limits[edge])>.009 || b<=low || b>=high)continue;
      bins[std::min(11,int(12*(b-low)/(high-low)))].push_back(q);
    }
    std::vector<EdgeSample> group;double first=1,last=-1;
    for(const auto &bin:bins) {
      if(bin.size()<2)continue;
      std::vector<double> across,length;
      for(const auto &p:bin){across.push_back(axis==0?p.x:p.y);length.push_back(along==0?p.x:p.y);}
      const double a=quantile(across,edge<2?.1:.9),b=quantile(length);
      first=std::min(first,b);last=std::max(last,b);
      group.push_back({world(seed,axis==0?cv::Point2d(a,b):cv::Point2d(b,a)),edge});
    }
    if(group.size()>=5 && last-first>=.42*(along==0?xmax-xmin:ymax-ymin)) {
      result.insert(result.end(),group.begin(),group.end());++count;
    }
  }
  return result;
}
bool key_supported(const cv::Mat &mask,const Transform &pose,double z,const Camera &cam,const Transform &base) {
  std::vector<cv::Point2d> points;
  // Green L at front-left (-X,+Y), replacing the orange perimeter there.
  for(double f:{.45,.65,.85})points.push_back(world(pose,{xmin+key_length*f,ymax-width/2}));
  for(double f:{.45,.65,.85})points.push_back(world(pose,{xmin+width/2,ymax-key_length*f}));
  for(double f:{.65,.85})for(double g:{.65,.85})points.push_back(world(pose,{xmin+key_length*f,ymax-key_length*g}));
  const auto pixels=project(points,z,cam,base);std::array<int,3> supported{};
  for(size_t i=0;i<pixels.size();++i) {
    const auto &p=pixels[i];const auto roi=cv::Rect(cvRound(p.x)-1,cvRound(p.y)-1,3,3);
    if((roi&cv::Rect(0,0,mask.cols,mask.rows))!=roi)return false;
    if(cv::countNonZero(mask(roi))>=4)++supported[i<3?0:i<6?1:2];
  }
  return supported[0]>=2 && supported[1]>=2 && supported[2]<=1;
}

// Flat reference patches stay clear of the perimeter and crowns. A coherent
// common stereo bias is reported, never applied to the grounded TF or depth.
void validate_depth(JawEstimate &estimate,const cv::Mat &image,const cv::Mat &depth,
                    const Camera &cam,const Transform &base,const Transform &pose,bool depth_verification) {
  const bool close=base.translation[2]-pose.translation[2]<=.50;
  const std::vector<cv::Point2d> references{{-.075,0},{.075,0},{-.030,-.014},{.030,-.014}};
  std::vector<cv::Point2d> world_refs;for(const auto &p:references)world_refs.push_back(world(pose,p));
  const auto pixels=project(world_refs,pose.translation[2]+top,cam,base);
  cv::Mat lab;cv::cvtColor(image,lab,cv::COLOR_BGR2Lab);
  std::vector<double> offsets;int white=0;
  for(const auto &p:pixels) {
    const auto roi=cv::Rect(cvRound(p.x)-2,cvRound(p.y)-2,5,5)&cv::Rect(0,0,image.cols,image.rows);
    if(roi.area()<20)continue;
    int plastic=0;std::vector<cv::Point> selected;std::vector<double> ranges;
    for(int y=roi.y;y<roi.br().y;++y)for(int x=roi.x;x<roi.br().x;++x) {
      const auto c=lab.at<cv::Vec3b>(y,x);
      if(c[0]<65 || c[2]>134 || std::hypot(c[1]-128,c[2]-128)>48)continue;
      ++plastic;if(!depth_verification)continue;
      const double z=depth.at<float>(y,x);
      if(std::isfinite(z)&&z>.1&&z<2.){selected.emplace_back(x,y);ranges.push_back(z);}
    }
    if(plastic>=.6*roi.area())++white;
    if(selected.size()<6)continue;
    std::vector<cv::Point2f> input(selected.begin(),selected.end()),rays;
    cv::undistortPoints(input,rays,cam.k,cam.distortion);
    std::vector<double> residuals;
    for(size_t i=0;i<ranges.size();++i)
      residuals.push_back(base.point(cv::Vec3d(rays[i].x,rays[i].y,1)*ranges[i])[2]-pose.translation[2]-top);
    const double mid=quantile(residuals);for(auto &v:residuals)v=std::abs(v-mid);
    if(quantile(residuals)<(close?.003:.006))offsets.push_back(mid);
  }
  if(white<3)throw std::runtime_error("Jaw edges: insufficient white base support inside outline");
  if(!depth_verification){estimate.inspection_ready=close;return;}
  std::vector<double> best;
  for(double centre:offsets) {
    std::vector<double> group;for(double value:offsets)if(std::abs(value-centre)<=(close?.004:.010)+1e-6)group.push_back(value);
    if(group.size()>best.size())best=group;
  }
  estimate.depth_support_markers=static_cast<int>(best.size());
  estimate.depth_bias_m=best.empty()?0.:quantile(best);
  if(best.size()>=3 && std::abs(estimate.depth_bias_m)>(close?.012:.025)+1e-6)
    throw std::runtime_error(cv::format("Jaw edges: coherent base depth contradicts support by %+.1f mm",estimate.depth_bias_m*1000));
  estimate.inspection_ready=close && best.size()>=3;
}
} // namespace

cv::Mat tape_colour_mask(const cv::Mat &image,const cv::Scalar &low,
                         const cv::Scalar &high,bool green) {
  if(image.type()!=CV_8UC3)throw std::invalid_argument("Tape colour mask requires BGR8");
  cv::Mat hsv,mask;cv::cvtColor(image,hsv,cv::COLOR_BGR2HSV);
  if(low[0]>high[0]) {
    cv::Mat near_zero;
    cv::inRange(hsv,low,cv::Scalar(179,high[1],high[2]),mask);
    cv::inRange(hsv,cv::Scalar(0,low[1],low[2]),high,near_zero);
    cv::bitwise_or(mask,near_zero,mask);
  } else cv::inRange(hsv,low,high,mask);
  if(green) {
    // Keep in sync with Python rack_colour.colour_masks(). A blue-lit white
    // plate must not join a pad, while low-red cyan-green tape stays visible.
    cv::Mat floating;image.convertTo(floating,CV_32F);
    std::vector<cv::Mat> channels;cv::split(floating,channels);
    const auto &b=channels[0],&g=channels[1],&r=channels[2];
    cv::Mat other,strongest;cv::max(b,r,other);cv::max(b,g,strongest);
    cv::Mat dominant=(g>=1.05*other)&(g>=other+8.);
    cv::Mat cyan=(g>=.90*b)&(r<=.30*strongest)&(g>=r+12.);
    cv::bitwise_and(mask,dominant|cyan,mask);
  }
  return mask;
}

JawEstimate localise_jaw_edges(const cv::Mat &image,const cv::Mat &depth,const Camera &cam,
                               const Transform &base,double support_z,const TapeColours &colours,
                               cv::Mat &overlay,bool depth_verification) {
  cam.validate();overlay=image.clone();
  if(image.type()!=CV_8UC3 || (depth_verification && (depth.type()!=CV_32FC1 || image.size()!=depth.size())) ||
      image.size()!=cv::Size(cam.width,cam.height) || !std::isfinite(support_z) || base.translation[2]<=support_z+.1)
    throw std::runtime_error("Jaw edges require aligned RGB-D and calibrated support/camera");
  auto orange=tape_colour_mask(image,colours.orange_low,colours.orange_high,false);
  auto green=tape_colour_mask(image,colours.green_low,colours.green_high,true);
  for(auto *mask:{&orange,&green}) {
    cv::morphologyEx(*mask,*mask,cv::MORPH_CLOSE,cv::getStructuringElement(cv::MORPH_RECT,{3,3}));
    cv::morphologyEx(*mask,*mask,cv::MORPH_OPEN,cv::getStructuringElement(cv::MORPH_RECT,{3,3}));
  }
  std::vector<cv::Point2d> points,keys;std::vector<double> angles;
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(orange,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_NONE);
  for(const auto &contour:contours) {
    if(cv::contourArea(contour)<10)continue;
    const auto metric=on_plane(contour,support_z+top,cam,base);
    if(metric.size()<8)continue;
    const auto rect=cv::minAreaRect(metric);
    if(std::max(rect.size.width,rect.size.height)<.032 || std::max(rect.size.width,rect.size.height)>.30)continue;
    points.insert(points.end(),metric.begin(),metric.end());
    double a=rect.angle*CV_PI/180.;
    if(std::none_of(angles.begin(),angles.end(),[&](double b){return std::abs(std::remainder(4*(a-b),2*CV_PI))<.06;}))angles.push_back(a);
  }
  cv::findContours(green,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_NONE);
  for(const auto &contour:contours) {
    if(cv::contourArea(contour)<8)continue;
    const auto metric=on_plane(contour,support_z+top,cam,base);
    if(metric.size()<4)continue;
    const auto rect=cv::minAreaRect(metric);const auto moment=cv::moments(metric);
    if(moment.m00>=.000035 && moment.m00<=.0004 && std::min(rect.size.width,rect.size.height)>=.009 &&
        std::max(rect.size.width,rect.size.height)<=.030)
      keys.emplace_back(moment.m10/moment.m00,moment.m01/moment.m00);
  }
  if(points.empty() || keys.empty())throw MarkersNotVisible(0,3,"Jaw edges: need orange edge spans and green front-left L");
  std::vector<Fit> fits;
  const double inset=(key_length*key_length+key_length*width-width*width)/(2*(2*key_length-width));
  for(const auto &key:keys)for(double angle:angles)for(int quarter=0;quarter<4;++quarter) {
    const double yaw=angle+quarter*CV_PI/2;
    Transform seed{{cos(yaw),-sin(yaw),0,sin(yaw),cos(yaw),0,0,0,1},{0,0,support_z}};
    const auto offset=world(seed,{xmin+inset,ymax-inset});seed.translation[0]=key.x-offset.x;seed.translation[1]=key.y-offset.y;
    int count=0;const auto all=samples(points,seed,count);if(count<3)continue;
    for(int omit=-1;omit<(count==4?4:0);++omit) {
      std::vector<EdgeSample> selected;for(const auto &p:all)if(p.edge!=omit)selected.push_back(p);
      auto pose=seed;
      for(int iteration=0;iteration<5;++iteration) {
        cv::Mat a(selected.size(),3,CV_64F),rhs(selected.size(),1,CV_64F),step;
        for(size_t i=0;i<selected.size();++i) {
          const auto &p=selected[i];const auto q=local(pose,p.world);const int axis=axes[p.edge];
          const double error=(axis==0?q.x:q.y)-limits[p.edge];
          const double weight=std::sqrt(std::min(1.,.001/std::max(1e-9,std::abs(error))));
          a.at<double>(i,0)=axis==0?-weight:0.;a.at<double>(i,1)=axis==1?-weight:0.;
          a.at<double>(i,2)=(axis==0?q.y:-q.x)*weight;rhs.at<double>(i)=-error*weight;
        }
        if(!cv::solve(a,rhs,step,cv::DECOMP_SVD))break;
        const double turn=step.at<double>(2);
        pose=pose*Transform{{cos(turn),-sin(turn),0,sin(turn),cos(turn),0,0,0,1},{step.at<double>(0),step.at<double>(1),0}};
      }
      double squared=0,worst=0;
      for(const auto &p:selected){const auto q=local(pose,p.world);const double e=(axes[p.edge]==0?q.x:q.y)-limits[p.edge];squared+=e*e;worst=std::max(worst,std::abs(e));}
      const double rms=std::sqrt(squared/selected.size());
      if(rms>.002 || worst>.004 || !key_supported(green,pose,support_z+top,cam,base))continue;
      int nearby=0,outside=0;
      for(const auto &p:points) {
        const auto q=local(pose,p);
        if(q.x<xmin-.018 || q.x>xmax+.018 || q.y<ymin-.018 || q.y>ymax+.018)continue;
        ++nearby;if(q.x<xmin-.004 || q.x>xmax+.004 || q.y<ymin-.004 || q.y>ymax+.004)++outside;
      }
      if(nearby && outside>.12*nearby)continue;
      fits.push_back({pose,rms,count-(omit>=0),selected});
    }
  }
  if(fits.empty())throw MarkersNotVisible(0,3,"Jaw edges: need three aligned edge spans and green L; check outer edges/visibility");
  std::sort(fits.begin(),fits.end(),[](const Fit &a,const Fit &b){return a.count!=b.count?a.count>b.count:a.rms<b.rms;});
  const auto &fit=fits.front();
  for(const auto &other:fits)if(other.count==fit.count &&
      (cv::norm(other.pose.translation-fit.pose.translation)>.004 || cv::norm(other.pose.rotation-fit.pose.rotation)>.12))
    throw std::runtime_error("Jaw edges ambiguous: multiple keyed outlines fit");
  JawEstimate estimate;estimate.camera_from_jaw=base.inverse()*fit.pose;
  estimate.reprojection_px=fit.rms*std::min(cam.k(0,0),cam.k(1,1))/estimate.camera_from_jaw.translation[2];
  estimate.markers=fit.count;estimate.geometry_error_m=fit.rms;
  validate_depth(estimate,image,depth,cam,base,fit.pose,depth_verification);
  std::vector<cv::Point2d> measured;for(const auto &p:fit.points)measured.push_back(p.world);
  for(const auto &p:project(measured,support_z+top,cam,base))cv::circle(overlay,p,2,{0,255,80},-1);
  std::vector<cv::Point2d> outline;
  for(const auto &p:std::vector<cv::Point2d>{{xmin,ymin},{xmax,ymin},{xmax,ymax},{xmin,ymax}})outline.push_back(world(fit.pose,p));
  const auto projected=project(outline,support_z+top,cam,base);
  for(int i=0;i<4;++i)cv::line(overlay,projected[i],projected[(i+1)%4],{255,190,50},1,cv::LINE_AA);
  return estimate;
}
} // namespace dental_perception
