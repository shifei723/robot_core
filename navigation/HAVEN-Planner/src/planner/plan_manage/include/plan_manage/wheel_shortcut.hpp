#pragma once
#include <Eigen/Core>
#include <vector>
#include <cmath>
#include <algorithm>
namespace haven_planner {
// Try a straight horizontal corridor while preserving the searched height
// profile. Unlike vertex-to-vertex shortcuts this can remove transverse grid
// quantization without interpolating a descent through the ceiling. Reject the
// entire candidate if any segment is not collision-free; never flatten Z.
template<class CollisionFree>
std::vector<Eigen::Vector3d> projectWheelPathToChord(const std::vector<Eigen::Vector3d>& path,
    double spacing,CollisionFree free) {
  if(path.size()<3 || !(spacing>0))return path;
  const Eigen::Vector2d chord=path.back().head<2>()-path.front().head<2>();
  const double length2=chord.squaredNorm();
  if(length2<1e-12)return path;
  auto candidate=path;double progress=0.;
  for(auto &p:candidate) {
    progress=std::max(progress,std::clamp((p.head<2>()-path.front().head<2>()).dot(chord)/length2,0.,1.));
    p.head<2>()=path.front().head<2>()+progress*chord;
  }
  const double yaw=std::atan2(chord.y(),chord.x());
  for(size_t i=1;i<candidate.size();++i) {
    const auto delta=(candidate[i]-candidate[i-1]).eval();
    const int n=std::max(1,int(std::ceil(delta.norm()/spacing)));
    for(int k=0;k<=n;++k)if(!free(candidate[i-1]+delta*(double(k)/n),yaw))return path;
  }
  return candidate;
}
template<class CollisionFree>
std::vector<Eigen::Vector3d> shortcutWheelPath(const std::vector<Eigen::Vector3d>& path,
    double spacing,CollisionFree free) {
  if(path.size()<3 || !(spacing>0)) return path;
  std::vector<Eigen::Vector3d> result{path.front()};
  size_t current=0;
  while(current+1<path.size()) {
    size_t next=current+1;
    for(size_t candidate=path.size()-1;candidate>current+1;--candidate) {
      const Eigen::Vector3d delta=path[candidate]-path[current];
      const double yaw=std::atan2(delta.y(),delta.x());
      const int n=std::max(1,static_cast<int>(std::ceil(delta.norm()/spacing)));
      bool clear=true;
      for(int k=0;k<=n;++k) if(!free(path[current]+delta*(double(k)/n),yaw)) {clear=false;break;}
      if(clear) {next=candidate;break;}
    }
    result.push_back(path[next]);current=next;
  }
  return result;
}
}
