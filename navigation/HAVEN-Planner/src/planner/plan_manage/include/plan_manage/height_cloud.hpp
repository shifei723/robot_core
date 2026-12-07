#pragma once
#include <Eigen/Core>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>
namespace haven_planner {
// XYZ remains occupied voxel centers. Optional metadata is a conservative
// observed surface bound, not a replacement pose or a fabricated free cloud.
inline bool readHeightCloud(const sensor_msgs::msg::PointCloud2& msg,
    std::vector<Eigen::Vector3d>& points,std::vector<double>& bounds,
    const Eigen::Vector3d* center=nullptr,double roi=std::numeric_limits<double>::infinity()) {
  points.clear();bounds.clear();
  const bool has_bound=std::any_of(msg.fields.begin(),msg.fields.end(),[](const auto& f){
    return f.name=="ceiling_lower_z" && f.datatype==sensor_msgs::msg::PointField::FLOAT32 && f.count==1;
  });
  try {
    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<float>> lower;
    if(has_bound)lower=std::make_unique<sensor_msgs::PointCloud2ConstIterator<float>>(msg,"ceiling_lower_z");
    sensor_msgs::PointCloud2ConstIterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z");
    for(;x!=x.end();++x,++y,++z) {
      if(std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z) &&
         (!center || (std::abs(*x-center->x())<roi && std::abs(*y-center->y())<roi))) {
        points.emplace_back(*x,*y,*z);
        if(lower)bounds.push_back(**lower);
      }
      if(lower)++(*lower);
    }
  } catch(const std::runtime_error&) {points.clear();bounds.clear();return false;}
  return true;
}
} // namespace haven_planner
