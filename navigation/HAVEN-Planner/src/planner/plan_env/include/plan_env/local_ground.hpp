#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace haven_planner::ground {
struct Config {
  double voxel_size=.10, seed_band=.15, distance=.02, max_tilt_deg=12.;
  double max_height_error=.04, max_radius=3., min_span=.4, support_margin=.15;
  double min_inlier_ratio=.35, max_below_ratio=.03;
  int min_points=25, max_samples=600, iterations=64;
  bool valid() const {
    return std::isfinite(voxel_size)&&voxel_size>0 &&std::isfinite(seed_band)&&seed_band>0 &&
      std::isfinite(distance)&&distance>0 &&distance<=.05 &&std::isfinite(max_tilt_deg)&&max_tilt_deg>=0&&max_tilt_deg<=30 &&
      std::isfinite(max_height_error)&&max_height_error>0 &&std::isfinite(max_radius)&&max_radius>0 &&
      std::isfinite(min_span)&&min_span>0 &&std::isfinite(support_margin)&&support_margin>=0 &&
      std::isfinite(min_inlier_ratio)&&min_inlier_ratio>0&&min_inlier_ratio<=1 &&
      std::isfinite(max_below_ratio)&&max_below_ratio>=0&&max_below_ratio<.5 &&
      min_points>=3&&max_samples>=min_points&&max_samples<=5000&&iterations>0&&iterations<=512;
  }
};
struct Plane {
  Eigen::Vector3d normal{0,0,1}; double d=0;
  Eigen::Vector2d lower{0,0},upper{0,0}; bool valid=false;
  double height(double x,double y) const {return -(normal.x()*x+normal.y()*y+d)/normal.z();}
  bool supports(double x,double y,double margin) const {
    return valid&&x>=lower.x()-margin&&x<=upper.x()+margin&&y>=lower.y()-margin&&y<=upper.y()+margin;
  }
};
struct Result {
  Plane plane; std::vector<std::uint8_t> ground;
  std::string reason="no_model"; size_t samples=0,inliers=0,ground_count=0;
  double rms=0,height_error=0;
};
// Ground endpoints are misses. A measured obstacle hit wins over any number of
// free rays in that voxel within the same frame; do not erase a wall/curb foot.
inline bool occupiedVote(int hits,int total,bool ground_filter_enabled) {
  return ground_filter_enabled ? hits>0 : hits>=total-hits;
}
Result classify(const std::vector<Eigen::Vector3d>& input,size_t count,
                       const Eigen::Vector3d& sensor,double expected_z,double max_ray,const Config& c);
} // namespace haven_planner::ground
