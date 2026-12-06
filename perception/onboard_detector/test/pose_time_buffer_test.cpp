#include "onboard_detector/poseTimeBuffer.h"
#include <cassert>
#include <iostream>
using namespace onboardDetector;
TimedPose pose(double t,double x,double yaw=0.){TimedPose p;p.time=t;p.position.x()=x;p.orientation=Eigen::Quaterniond(Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()));p.frame="world";p.child="base_link";return p;}
int main(){
 PoseTimeBuffer b(.2);TimedPose p;double gap;
 assert(b.sample(1.,p,gap)==PoseTimeBuffer::Match::AwaitFuture);
 b.insert(pose(1.,0.));assert(b.sample(1.,p,gap)==PoseTimeBuffer::Match::Exact);
 assert(b.sample(1.05,p,gap)==PoseTimeBuffer::Match::AwaitFuture); // no stale latest-pose fallback
 b.insert(pose(1.1,1.,M_PI/2));assert(b.sample(1.05,p,gap)==PoseTimeBuffer::Match::Interpolated);
 assert(std::abs(p.position.x()-.5)<1e-9);assert(std::abs(p.orientation.angularDistance(Eigen::Quaterniond(Eigen::AngleAxisd(M_PI/4,Eigen::Vector3d::UnitZ()))))<1e-9);
 b.insert(pose(1.5,4.));assert(b.sample(1.3,p,gap)==PoseTimeBuffer::Match::GapTooWide);
 // Out-of-order genuine bracketing poses can fill a gap; oversized gaps cannot extrapolate.
 b.insert(pose(1.3,2.));assert(b.sample(1.2,p,gap)==PoseTimeBuffer::Match::Interpolated);
 TimedPose bad=pose(1.6,0.);bad.orientation.coeffs().setZero();assert(b.insert(bad)==PoseTimeBuffer::Insert::Invalid);
 bad=pose(1.6,0.);bad.position.x()=NAN;assert(b.insert(bad)==PoseTimeBuffer::Insert::Invalid);
 auto changed=pose(1.6,0.);changed.frame="new_world";assert(b.insert(changed)==PoseTimeBuffer::Insert::FrameChanged);assert(b.size()==1);
 assert(b.insert(pose(1.4,0.))==PoseTimeBuffer::Insert::OldFrame);assert(b.size()==1);
 assert(retainTrackAcrossGap(10.4,10.,.8));assert(!retainTrackAcrossGap(10.9,10.,.8));assert(!retainTrackAcrossGap(9.9,10.,.8));
 // Quaternion antipodes represent the same orientation and must interpolate safely.
 b.clear();auto a=pose(2.,0.,3.);auto c=pose(2.1,1.,3.);c.orientation.coeffs()*=-1;b.insert(a);b.insert(c);assert(b.sample(2.05,p,gap)==PoseTimeBuffer::Match::Interpolated);assert(p.orientation.angularDistance(a.orientation)<1e-9);
 // Cache matching preserves original poses and rejects time differences >10 ms.
 b.clear();b.insert(pose(3.,4.));
 assert(b.nearest(3.006,.01,p,gap)==PoseTimeBuffer::Match::Nearest);
 assert(std::abs(p.time-3.)<1e-12&&std::abs(p.position.x()-4.)<1e-12&&std::abs(gap+.006)<1e-9);
 assert(b.nearest(3.02,.01,p,gap)==PoseTimeBuffer::Match::AwaitFuture);
 b.insert(pose(3.04,8.));assert(b.nearest(3.02,.01,p,gap)==PoseTimeBuffer::Match::GapTooWide);
 // A late out-of-order sample can resolve a waiting depth without interpolation.
 b.insert(pose(3.025,7.));assert(b.nearest(3.02,.01,p,gap)==PoseTimeBuffer::Match::Nearest);
 assert(std::abs(p.time-3.025)<1e-12&&p.position.x()==7.);
 assert(b.nearest(2.9,.01,p,gap)==PoseTimeBuffer::Match::BeforeHistory);
 std::cout<<"PASS: exact/interpolated poses, SLERP, bounded gaps, no extrapolation, invalid/old frames, timed retention\n";
}
