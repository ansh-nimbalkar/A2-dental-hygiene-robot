#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <numeric>
#include <optional>
#include <string>
#include <vector>

namespace dental_perception {
struct Exposure {
  int64_t stamp_ns;
  std::string frame;
  uint32_t width, height;
};
struct RgbdChoice { std::size_t rgb; std::optional<std::size_t> depth; };

// Shared C++ selection policy for localisation, inspection and cloud preview.
// Callback must be nonblocking and check the EXACT exposure, never time zero.
// CameraInfo may be latched; its frame/resolution must match both images.
inline std::optional<RgbdChoice> select_rgbd(
    const std::vector<Exposure> &rgb, const std::vector<Exposure> &depth,
    const std::optional<Exposure> &info, int64_t now_ns,
    int64_t rgb_after, int64_t depth_after,
    const std::function<bool(const Exposure &)> &ready,
    std::string &reason, bool require_depth=true) {
  reason=require_depth?"Waiting for fresh synchronised RGB-D/CameraInfo":"Waiting for fresh RGB/CameraInfo";
  if(!info){reason="Waiting for CameraInfo";return std::nullopt;}
  auto fresh=[&](const Exposure &frame,int64_t after){
    const auto age=now_ns-frame.stamp_ns;
    return frame.stamp_ns>0 && frame.stamp_ns>after && age>=-100000000 && age<700000000;
  };
  std::vector<std::size_t> colours(rgb.size());std::iota(colours.begin(),colours.end(),0);
  std::sort(colours.begin(),colours.end(),[&](auto a,auto b){return rgb[a].stamp_ns>rgb[b].stamp_ns;});
  bool waiting_tf=false;
  for(auto i:colours){
    const auto &colour=rgb[i];if(!fresh(colour,rgb_after))continue;
    if(!require_depth){
      if(colour.frame.empty() || colour.frame!=info->frame || !colour.width || !colour.height ||
         colour.width!=info->width || colour.height!=info->height){
        reason="RGB/CameraInfo registration or resolution mismatch";continue;
      }
      if(ready && !ready(colour)){reason="Waiting for exposure-time TF";continue;}
      return RgbdChoice{i,std::nullopt};
    }
    std::vector<std::size_t> matches;
    for(std::size_t j=0;j<depth.size();++j){
      const auto &surface=depth[j];if(!fresh(surface,depth_after))continue;
      if(std::llabs(colour.stamp_ns-surface.stamp_ns)>50000000)continue;
      if(colour.frame.empty() || colour.frame!=surface.frame || colour.frame!=info->frame ||
         colour.width==0 || colour.height==0 || colour.width!=surface.width ||
         colour.height!=surface.height || colour.width!=info->width || colour.height!=info->height){
        if(!waiting_tf)reason="RGB-D/CameraInfo registration or resolution mismatch";
        continue;
      }
      matches.push_back(j);
    }
    std::sort(matches.begin(),matches.end(),[&](auto a,auto b){
      const auto da=std::llabs(depth[a].stamp_ns-colour.stamp_ns),db=std::llabs(depth[b].stamp_ns-colour.stamp_ns);
      return da!=db?da<db:depth[a].stamp_ns>depth[b].stamp_ns;
    });
    for(auto j:matches){
      if(ready && (!ready(colour) || !ready(depth[j]))){
        reason="Waiting for exposure-time TF";waiting_tf=true;continue;
      }
      return RgbdChoice{i,j};
    }
  }
  return std::nullopt;
}
} // namespace dental_perception
