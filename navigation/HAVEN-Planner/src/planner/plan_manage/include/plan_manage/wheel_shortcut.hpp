#pragma once
#include <Eigen/Core>
#include <vector>
#include <cmath>
#include <algorithm>
namespace haven_planner {
// A wheel corridor has two independent freedoms: horizontal progress and body
// height. Projecting lattice vertices alone preserves a height schedule that may
// be valid only on the detour. Recompute a conservative height profile along a
// visible XY chord instead. The supplied predicate retains both inflated search
// and execution-envelope checks; a wall/unknown/too-low ceiling rejects the
// entire primitive. No scene coordinates or prescribed world heading are used.
template<class CollisionFree>
std::vector<Eigen::Vector3d> heightAwareWheelChord(const Eigen::Vector3d& start,
    const Eigen::Vector3d& goal,double minimum_height,double spacing,
    double height_step,double height_slope,CollisionFree free) {
  const Eigen::Vector2d delta=goal.head<2>()-start.head<2>();
  const double length=delta.norm();
  if(length<spacing || spacing<=0. || height_step<=0. || height_slope<=0. ||
     !start.allFinite() || !goal.allFinite() || !std::isfinite(minimum_height))return {};
  const double yaw=std::atan2(delta.y(),delta.x());
  const int n=std::max(1,int(std::ceil(length/spacing)));
  const double ds=length/n;
  std::vector<Eigen::Vector3d> points;
  for(int i=0;i<=n;++i) {
    Eigen::Vector3d p=start+(goal-start)*(double(i)/n);
    const double top=p.z();
    if(top<minimum_height-1e-9)return {};
    bool found=false;
    const int levels=std::max(1,int(std::ceil((top-minimum_height)/height_step)));
    for(int j=0;j<=levels;++j) {
      p.z()=std::max(minimum_height,top-j*height_step);
      bool clear=free(p,yaw);
      // Check the sample cell on either side too: a voxel/ceiling edge can
      // lie between sample centers. Final segment checks remain mandatory.
      for(double half:{-.5,.5}) {
        Eigen::Vector3d q=p;
        q.head<2>()=start.head<2>()+delta*std::clamp((i+half)/n,0.,1.);
        clear=clear && free(q,yaw);
      }
      if(clear) {found=true;break;}
    }
    if(!found)return {};
    points.push_back(p);
  }
  // Lower in advance and restore progressively. Vertical endpoint segments are
  // allowed (and checked) if the current/goal height cannot meet this slope.
  for(int i=1;i<=n;++i)points[i].z()=std::min(points[i].z(),points[i-1].z()+height_slope*ds);
  for(int i=n-1;i>=0;--i)points[i].z()=std::min(points[i].z(),points[i+1].z()+height_slope*ds);
  points.insert(points.begin(),start);points.push_back(goal);
  for(size_t i=1;i<points.size();++i) {
    const Eigen::Vector3d d=points[i]-points[i-1];
    const int count=std::max(1,int(std::ceil(d.norm()/spacing)));
    for(int j=0;j<=count;++j)
      if(!free(points[i-1]+d*(double(j)/count),yaw))return {};
  }
  return points;
}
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
