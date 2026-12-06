#ifndef ONBOARD_DETECTOR_POSE_TIME_BUFFER_H
#define ONBOARD_DETECTOR_POSE_TIME_BUFFER_H
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <deque>
#include <string>
namespace onboardDetector {
struct TimedPose {
  double time=0.;
  Eigen::Vector3d position=Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation=Eigen::Quaterniond::Identity();
  std::string frame,child;
};
// Pure timestamp interpolation: never replaces a depth-time pose with "latest".
class PoseTimeBuffer {
 public:
  enum class Match { Exact, Nearest, Interpolated, BeforeHistory, AwaitFuture, GapTooWide };
  enum class Insert { Accepted, FrameChanged, Invalid, OldFrame };
  explicit PoseTimeBuffer(double max_gap=.2):max_gap_(max_gap) {}
  void clear(){poses_.clear();}
  size_t size()const{return poses_.size();}
  Insert insert(TimedPose p) {
    if(!std::isfinite(p.time)||p.time<0||!p.position.allFinite()||
       !p.orientation.coeffs().allFinite()||std::abs(p.orientation.norm()-1.)>.05||p.frame.empty())return Insert::Invalid;
    p.orientation.normalize();bool changed=false;
    if(!poses_.empty()&&(p.frame!=poses_.back().frame||p.child!=poses_.back().child)) {
      if(p.time<poses_.back().time)return Insert::OldFrame;
      clear();changed=true;
    }
    if(!poses_.empty()&&p.time<poses_.back().time-2.)return Insert::OldFrame;
    auto it=std::lower_bound(poses_.begin(),poses_.end(),p.time,[](const auto&a,double t){return a.time<t;});
    if(it!=poses_.end()&&std::abs(it->time-p.time)<1e-6)*it=p;else poses_.insert(it,p);
    while(poses_.size()>256||(!poses_.empty()&&poses_.back().time-poses_.front().time>2.))poses_.pop_front();
    return changed?Insert::FrameChanged:Insert::Accepted;
  }
  // Return an actual cached pose, never interpolate or extrapolate it.
  // delta retains pose.time-depth.time even when outside tolerance, for auditing.
  Match nearest(double t,double tolerance,TimedPose& out,double& delta) const {
    delta=0.;if(poses_.empty())return Match::AwaitFuture;
    auto hi=std::lower_bound(poses_.begin(),poses_.end(),t,[](const auto&a,double x){return a.time<x;});
    auto best=hi;
    if(hi==poses_.end())best=std::prev(hi);
    else if(hi!=poses_.begin()&&t-std::prev(hi)->time<=hi->time-t)best=std::prev(hi);
    out=*best;delta=best->time-t;
    if(std::abs(delta)<=1e-6)return Match::Exact;
    if(std::abs(delta)<=tolerance+1e-9)return Match::Nearest;
    if(t<poses_.front().time)return Match::BeforeHistory;
    if(t>poses_.back().time)return Match::AwaitFuture;
    return Match::GapTooWide;
  }
  Match sample(double t,TimedPose& out,double& gap) const {
    gap=0.;if(poses_.empty())return Match::AwaitFuture;
    auto hi=std::lower_bound(poses_.begin(),poses_.end(),t,[](const auto&a,double x){return a.time<x;});
    if(hi!=poses_.end()&&std::abs(hi->time-t)<1e-6){out=*hi;out.time=t;return Match::Exact;}
    if(hi!=poses_.begin()&&std::abs(std::prev(hi)->time-t)<1e-6){out=*std::prev(hi);out.time=t;return Match::Exact;}
    if(hi==poses_.begin())return Match::BeforeHistory;
    if(hi==poses_.end())return Match::AwaitFuture;
    const auto& lo=*std::prev(hi);gap=hi->time-lo.time;
    if(gap>max_gap_+1e-9)return Match::GapTooWide;
    const double alpha=(t-lo.time)/gap;out=lo;out.time=t;
    out.position=(1-alpha)*lo.position+alpha*hi->position;
    out.orientation=lo.orientation.slerp(alpha,hi->orientation).normalized();return Match::Interpolated;
  }
 private:
  double max_gap_;std::deque<TimedPose> poses_;
};
inline bool retainTrackAcrossGap(double now,double last_real,double horizon) {
 return std::isfinite(now)&&std::isfinite(last_real)&&now>=last_real&&now-last_real<=horizon+1e-6;
}
}
#endif
