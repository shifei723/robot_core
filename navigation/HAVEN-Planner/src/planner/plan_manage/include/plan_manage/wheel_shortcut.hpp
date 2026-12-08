#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>
namespace haven_planner {
// Check the regular samples AND every map-cell transition of the front/rear
// footprint centres. A short occupied interval near a voxel corner can fall
// between uniformly spaced samples, even when a cubic preserves that segment.
template<class CollisionFree>
bool gridAwareWheelSegmentFree(const Eigen::Vector3d& a,const Eigen::Vector3d& b,
    double yaw,double spacing,CollisionFree free,double resolution=0.,
    const std::vector<double>& offsets={}) {
  if(!a.allFinite() || !b.allFinite() || spacing<=0.)return false;
  const Eigen::Vector3d delta=b-a;
  std::vector<double> times{0.,1.};
  const int n=std::max(1,int(std::ceil(delta.norm()/spacing)));
  for(int i=1;i<n;++i)times.push_back(double(i)/n);
  if(resolution>0. && std::isfinite(resolution)) {
    std::vector<double> radii=offsets;radii.push_back(0.);
    for(double radius:radii)for(double sign:{-1.,1.}) {
      if(!std::isfinite(radius))return false;
      const Eigen::Vector3d shifted=a+Eigen::Vector3d(sign*radius*std::cos(yaw),sign*radius*std::sin(yaw),0.);
      for(int axis=0;axis<3;++axis) {
        if(std::abs(delta[axis])<1e-12)continue;
        const double low=std::min(shifted[axis],shifted[axis]+delta[axis]);
        const double high=std::max(shifted[axis],shifted[axis]+delta[axis]);
        for(double cell=std::floor(low/resolution)+1.;cell*resolution<high;cell+=1.) {
          const double t=(cell*resolution-shifted[axis])/delta[axis];
          if(t>0. && t<1.)times.push_back(t);
        }
      }
    }
  }
  std::sort(times.begin(),times.end());
  times.erase(std::unique(times.begin(),times.end(),[](double x,double y){return std::abs(x-y)<1e-12;}),times.end());
  for(size_t i=0;i<times.size();++i) {
    if(!free(a+delta*times[i],yaw))return false;
    if(i==0)continue;
    const double lo=times[i-1],hi=times[i],epsilon=std::min(1e-8,(hi-lo)*.25);
    for(double t:{lo+epsilon,(lo+hi)*.5,hi-epsilon})
      if(!free(a+delta*t,yaw))return false;
  }
  return true;
}

// Remove duplicate/collinear vertices only; retain the searched polyline's
// corners and height transitions. The final spline remains independently checked.
inline std::vector<Eigen::Vector3d> compactWheelPolyline(const std::vector<Eigen::Vector3d>& path) {
  std::vector<Eigen::Vector3d> out;
  for(const auto& p:path) {
    if(!out.empty() && (p-out.back()).norm()<1e-10)continue;
    while(out.size()>=2) {
      const Eigen::Vector3d u=out.back()-out[out.size()-2],v=p-out.back();
      if(u.dot(v)<0. || u.cross(v).norm()>1e-10*std::max(1.,u.norm()*v.norm()))break;
      out.pop_back();
    }
    out.push_back(p);
  }
  return out;
}
// A wheel corridor has two independent freedoms: horizontal progress and body
// height. Projecting lattice vertices alone preserves a height schedule that may
// be valid only on the detour. Recompute a conservative height profile along a
// visible XY chord instead. The supplied predicate retains both inflated search
// and execution-envelope checks; a wall/unknown/too-low ceiling rejects the
// entire primitive. No scene coordinates or prescribed world heading are used.
template<class CollisionFree>
std::vector<Eigen::Vector3d> heightAwareWheelChord(const Eigen::Vector3d& start,
    const Eigen::Vector3d& goal,double minimum_height,double spacing,
    double height_step,double height_slope,CollisionFree free,
    Eigen::Vector3d* rejected=nullptr,int* rejection_reason=nullptr,
    double resolution=0.,const std::vector<double>& offsets={}) {
  if(rejected)rejected->setConstant(std::numeric_limits<double>::quiet_NaN());
  if(rejection_reason)*rejection_reason=0;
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
    if(!found) {if(rejected)*rejected=p;if(rejection_reason)*rejection_reason=3;return {};}
    points.push_back(p);
  }
  // Lower in advance and restore progressively. Vertical endpoint segments are
  // allowed (and checked) if the current/goal height cannot meet this slope.
  for(int i=1;i<=n;++i)points[i].z()=std::min(points[i].z(),points[i-1].z()+height_slope*ds);
  for(int i=n-1;i>=0;--i)points[i].z()=std::min(points[i].z(),points[i+1].z()+height_slope*ds);
  points.insert(points.begin(),start);points.push_back(goal);
  for(size_t i=1;i<points.size();++i) {
    if(!gridAwareWheelSegmentFree(points[i-1],points[i],yaw,spacing,free,resolution,offsets)) {
      if(rejected)*rejected=points[i];
      if(rejection_reason)*rejection_reason=4;
      return {};
    }
  }
  return points;
}
// Try a straight horizontal corridor while preserving the searched height
// profile. Unlike vertex-to-vertex shortcuts this can remove transverse grid
// quantization without interpolating a descent through the ceiling. Reject the
// entire candidate if any segment is not collision-free; never flatten Z.
template<class CollisionFree>
std::vector<Eigen::Vector3d> projectWheelPathToChord(const std::vector<Eigen::Vector3d>& path,
    double spacing,CollisionFree free,double resolution=0.,const std::vector<double>& offsets={}) {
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
    if(!gridAwareWheelSegmentFree(candidate[i-1],candidate[i],yaw,spacing,free,resolution,offsets))return path;
  }
  return candidate;
}
template<class CollisionFree>
std::vector<Eigen::Vector3d> shortcutWheelPath(const std::vector<Eigen::Vector3d>& path,
    double spacing,CollisionFree free,double resolution=0.,const std::vector<double>& offsets={}) {
  if(path.size()<3 || !(spacing>0)) return path;
  std::vector<Eigen::Vector3d> result{path.front()};
  size_t current=0;
  while(current+1<path.size()) {
    auto clear_segment=[&](size_t candidate) {
      const Eigen::Vector3d delta=path[candidate]-path[current];
      const double yaw=std::atan2(delta.y(),delta.x());
      return gridAwareWheelSegmentFree(path[current],path[candidate],yaw,spacing,free,resolution,offsets);
    };
    size_t next=path.size()-1;
    if(!clear_segment(next)) {
      // Bound the number of failed long visibility tests. Visibility need not
      // be monotone: bisection may retain more vertices, but every accepted
      // segment is explicitly checked. Safety never relies on monotonicity.
      size_t low=current+1,high=path.size()-2;
      if(!clear_segment(low))return path; // preserve seed for final rejection
      while(low<high) {
        const size_t mid=low+(high-low+1)/2;
        if(clear_segment(mid))low=mid;else high=mid-1;
      }
      next=low;
    }
    result.push_back(path[next]);current=next;
  }
  return result;
}
// The minimum-height fallback promises to descend in place, traverse, then
// restore in place. Simplify ONLY its constant-height horizontal part; a
// visibility shortcut across the vertical corners can reintroduce a sloping
// entry that clips a discontinuous ceiling/inflation boundary.
template<class CollisionFree>
std::vector<Eigen::Vector3d> lowWheelCorridor(const std::vector<Eigen::Vector3d>& seed,
    const Eigen::Vector3d& start,const Eigen::Vector3d& goal,double low,
    double spacing,CollisionFree free,double resolution=0.,const std::vector<double>& offsets={}) {
  std::vector<Eigen::Vector3d> horizontal{{start.x(),start.y(),low}};
  for(const auto& p:seed)horizontal.emplace_back(p.x(),p.y(),low);
  horizontal.emplace_back(goal.x(),goal.y(),low);
  horizontal=shortcutWheelPath(horizontal,spacing,free,resolution,offsets);
  std::vector<Eigen::Vector3d> result{start};
  result.insert(result.end(),horizontal.begin(),horizontal.end());
  result.push_back(goal);
  return result;
}

}
