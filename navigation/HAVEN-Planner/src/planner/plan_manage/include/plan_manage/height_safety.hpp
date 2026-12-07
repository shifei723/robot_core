#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include <Eigen/Core>

namespace haven_planner {
// Geometry shared by the controller and unit tests. Input points are occupied
// voxel centres, not ground truth. Legacy points keep their half-cell extent;
// measured surfaces can supply a conservative lower-bound certificate.
struct HeightSafety {
  double radius{0.25}, offset{0.18}, resolution{0.05};
  double top{0.328}, margin{0.03}, ground{0.0};
  std::vector<Eigen::Vector3d> occupied;
  // Empty for legacy whole-voxel clouds. Invalid/high bounds fall back to the
  // original voxel bottom; metadata can never claim a surface above the cell.
  std::vector<double> ceiling_lower_bounds;

  double maxBaseHeight(const Eigen::Vector3d &base, double yaw) const {
    double ceiling=std::numeric_limits<double>::infinity();
    const double r=radius+resolution*std::sqrt(2.0)*0.5;
    for (size_t index=0;index<occupied.size();++index) {
      const auto& p=occupied[index];
      double bottom=p.z()-resolution*.5;
      if(index<ceiling_lower_bounds.size() && std::isfinite(ceiling_lower_bounds[index]) &&
          ceiling_lower_bounds[index]<=p.z()+resolution*.5+1e-6)
        bottom=ceiling_lower_bounds[index];
      if (p.z()<=ground+resolution || p.z()>1.0+ground) continue;
      if (std::abs(p.x()-base.x())>offset+r || std::abs(p.y()-base.y())>offset+r) continue;
      for (int side: {-1,1}) {
        const double dx=p.x()-base.x()-side*offset*std::cos(yaw);
        const double dy=p.y()-base.y()-side*offset*std::sin(yaw);
        if (dx*dx+dy*dy<=r*r) ceiling=std::min(ceiling,bottom);
      }
    }
    return ceiling-top-margin;
  }

  double sweptMaxBaseHeight(Eigen::Vector3d base, double yaw,
                             double v, double w, double horizon) const {
    double limit=maxBaseHeight(base,yaw);
    const int steps=std::max(1,static_cast<int>(std::ceil(horizon/0.025)));
    const double dt=horizon/steps;
    for(int i=0;i<steps;++i) {
      base.x()+=v*dt*std::cos(yaw+w*dt*0.5);
      base.y()+=v*dt*std::sin(yaw+w*dt*0.5);
      yaw+=w*dt;
      limit=std::min(limit,maxBaseHeight(base,yaw));
    }
    return limit;
  }
};
} // namespace haven_planner
