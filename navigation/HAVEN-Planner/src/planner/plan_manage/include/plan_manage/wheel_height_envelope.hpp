#pragma once
#include <cmath>
#include <algorithm>
namespace haven_planner {
struct HeightCommandReference {
  double planned_ground,current_ground,base_offset;
  double rebaseWorldTarget(double planned_world_z) const {
    return planned_world_z+current_ground-planned_ground;
  }
  double currentOffset() const {return current_ground+base_offset;}
};
// Relative FK limits must translate with the estimated ground in the VIO frame.
inline bool wheelHeightWithinEnvelope(double z,double ground,double minimum,double maximum,
                                     double top,double margin,double ceiling,double reference_tolerance=1e-6) {
  if(!std::isfinite(z)||!std::isfinite(ground)||!std::isfinite(minimum)||!std::isfinite(maximum)||
     !std::isfinite(top)||!std::isfinite(margin)||!std::isfinite(reference_tolerance)||reference_tolerance<0||reference_tolerance>.005||maximum<minimum||top<0||margin<0||std::isnan(ceiling)) return false;
  return z>=ground+minimum-reference_tolerance && z<=ground+maximum+1e-6 &&
         (!std::isfinite(ceiling)||std::max(z,ground+minimum)+top+margin<=ceiling+1e-6);
}
}
