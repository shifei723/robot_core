#include <plan_manage/spatial_tracker.hpp>
#include <plan_manage/static_motion_safety.hpp>
#include <plan_manage/wheel_shortcut.hpp>
#include <Eigen/Geometry>
#include <cassert>
#include <iostream>
using namespace haven_planner;
void verifyVoxelBoundaryVisibility();
void verifyPolylineCompaction();
int main(){
 verifyVoxelBoundaryVisibility();verifyPolylineCompaction();
 // Visibility primitive must work at arbitrary heading, descend from actual
 // ceiling evidence, and reject a wall rather than drive straight through it.
 for(double angle:{0.,.7,2.1}) {
   const Eigen::Vector2d along(std::cos(angle),std::sin(angle));
   auto ceiling=[along](const Eigen::Vector3d& p,double){
     const double x=p.head<2>().dot(along);
     return p.z()>=.15 && (x<.8 || x>1.2 || p.z()<=.23);
   };
   Eigen::Vector3d a(0,0,.32),b(2*along.x(),2*along.y(),.32);
   auto chord=heightAwareWheelChord(a,b,.15,.01,.01,.2,ceiling);
   assert(!chord.empty() && (chord.front()-a).norm()<1e-9 && (chord.back()-b).norm()<1e-9);
   for(const auto& p:chord) {
     assert(ceiling(p,angle));
     assert(std::abs(p.x()*along.y()-p.y()*along.x())<1e-9);
   }
   auto wall=[along](const Eigen::Vector3d& p,double){
     return std::abs(p.head<2>().dot(along)-1.)>.1;
   };
   assert(heightAwareWheelChord(a,b,.15,.01,.01,.2,wall).empty());
 }
 // Dense height paths must not trigger a quadratic sweep of long rejected
 // shortcuts. This bound counts real collision predicate evaluations.
 {
   std::vector<Eigen::Vector3d> dense;
   for(int i=0;i<=400;++i){double x=i*.005;dense.emplace_back(x,0,std::min(.32,.2+.6*std::max({0.,1.-x,x-1.5})));}
   int evaluations=0;
   auto cap=[&](const Eigen::Vector3d& p,double){++evaluations;return p.x()<1. || p.x()>1.5 || p.z()<=.21+1e-9;};
   auto shortened=shortcutWheelPath(dense,.005,cap);
   std::cout<<"Dense shortcut collision queries="<<evaluations<<"\n";
   assert(evaluations<10000);
   for(size_t i=1;i<shortened.size();++i)for(int k=0;k<=100;++k)
     assert(cap(shortened[i-1]+(shortened[i]-shortened[i-1])*(k/100.),0.));
 }
 {
   const Eigen::Vector3d a(0,0,.28),b(4,0,.28);
   auto ceiling=[](const Eigen::Vector3d& p,double){return p.x()<=1.7 || p.x()>=3.3 || p.z()<.20;};
   auto low=lowWheelCorridor({a,{2,0,.1722},b},a,b,.1722,.02,ceiling);
   assert(low.size()>=4);
   assert((low[0]-low[1]).head<2>().norm()<1e-10);
   assert((low.back()-low[low.size()-2]).head<2>().norm()<1e-10);
   for(size_t i=1;i+1<low.size();++i)assert(std::abs(low[i].z()-.1722)<1e-10);
   for(size_t i=1;i<low.size();++i)for(int k=0;k<=1000;++k)
     assert(ceiling(low[i-1]+(low[i]-low[i-1])*(k/1000.),0.));
 }
 auto far=[](const Eigen::Vector3d&p,double){return p.x()<1.;};
 auto near=[](const Eigen::Vector3d&p,double){return p.x()<.1;};
 assert(brakingMotionFree(Eigen::Vector3d::Zero(),0.,.5,0.,.5,0.,.5,far));
 assert(!brakingMotionFree(Eigen::Vector3d::Zero(),0.,.5,0.,.5,0.,.5,near));
 assert(!brakingMotionFree(Eigen::Vector3d::Zero(),0.,0.,0.,.4,0.,.5,near));

 assert(std::abs(spatialCollisionArrival(.25,0.,.5)-1.)<1e-9);
 assert(spatialCollisionArrival(.5,.5,.5)<1.);
 assert(spatialCollisionArrival(.5,.5,0.)==1.);
 assert(spatialCollisionArrival(0.,.5,.5)==0.);
 SpatialTracker tracker;std::vector<SpatialSample> path;
 for(int i=0;i<=500;++i) path.push_back({{i*.01,0,.25},i*.02,i*.01,0.});
 tracker.setPath(path);double x=0.,last=0.;
 for(int i=0;i<600;++i){auto cmd=tracker.step({x,0},0,.01,.5,1,.5,.15);
 assert(cmd.v>=0 && cmd.v<=.5);assert(std::abs(cmd.v-last)<=.005001);assert(std::abs(cmd.w)<=1.);
 x+=cmd.v*.01;last=cmd.v;
 if(i==300){auto v=tracker.v;tracker.setPath(path);assert(tracker.v==v);}}
 assert(x>2.5);assert(tracker.v>.49);
 for(int i=0;i<1000;++i){auto cmd=tracker.step({x,0},0,.01,.5,1,.5,.15);x+=cmd.v*.01;
 assert(std::abs(cmd.v-last)<=.005001);last=cmd.v;}
 assert(std::abs(x-5.)<.15);assert(tracker.v<.02);
 auto stopped=tracker.step({x,0},0,.01,.5,1,.5,.15);assert(stopped.phase==path.back().t);

 std::vector<Eigen::Vector3d> bend{{0,0,0},{0,1,0},{1,1,0},{1,0,0}};
 auto free=[](const Eigen::Vector3d&p,double){return !(p.x()>.4 && p.x()<.6 && p.y()<.7);};
 auto shortened=shortcutWheelPath(bend,.01,free);
 assert(shortened.size()>=3); // direct shortcut would cut through the obstacle
 auto straight=shortcutWheelPath(bend,.01,[](const auto&,double){return true;});assert(straight.size()==2);
 // Height-changing paths need the same visibility simplification as planar
 // paths, while retaining low-clearance transitions. Check arbitrary headings.
 for(double angle:{0.,.7,1.8}) {
   Eigen::Rotation2Dd rotation(angle);
   std::vector<Eigen::Vector3d> height_path{{0,0,.32},{.4,.05,.22},
     {.8,-.07,.20},{1.3,.08,.20},{2.3,0,.20},{2.6,0,.32},{3,0,.32}};
   for(auto &p:height_path)p.head<2>()=rotation*p.head<2>().eval();
   auto ceiling_free=[&](const Eigen::Vector3d &p,double){
     Eigen::Vector2d local=rotation.inverse()*p.head<2>();
     return !(local.x()>=1. && local.x()<=2. && p.z()>.23);
   };
   auto projected=projectWheelPathToChord(height_path,.01,ceiling_free);
   for(size_t i=0;i<projected.size();++i) {
     const Eigen::Vector2d local=rotation.inverse()*projected[i].head<2>();
     assert(std::abs(local.y())<1e-9 && projected[i].z()==height_path[i].z());
   }
   std::vector<Eigen::Vector3d> detour{{0,0,.32},{.5,.6,.2},{2.5,.6,.2},{3,0,.32}};
   for(auto &p:detour)p.head<2>()=rotation*p.head<2>().eval();
   auto blocked=[&](const Eigen::Vector3d &p,double){
     const Eigen::Vector2d local=rotation.inverse()*p.head<2>();
     return !(local.x()>=1. && local.x()<=2. && std::abs(local.y())<.4);
   };
   auto retained=projectWheelPathToChord(detour,.01,blocked);
   for(size_t i=0;i<detour.size();++i)assert((retained[i]-detour[i]).norm()<1e-9);
   auto simplified=shortcutWheelPath(height_path,.01,ceiling_free);
   assert(simplified.size()<height_path.size() && simplified.size()>2);
   for(size_t i=1;i<simplified.size();++i)
     for(int k=0;k<=500;++k)
       assert(ceiling_free(simplified[i-1]+(simplified[i]-simplified[i-1])*(double(k)/500),0.));
 }
 SpatialTracker rate_limited;auto sharp_rate=path;
 for(auto &p:sharp_rate)p.curvature_rate=40.;rate_limited.setPath(sharp_rate);
 double sx=0.;for(int i=0;i<200;++i){auto cmd=rate_limited.step({sx,0},0,.01,.5,1,.5,.15);
 sx+=cmd.v*.01;assert(cmd.v<=std::sqrt(2./40.)+1e-8);}
 SpatialTracker turn;turn.setPath(path);turn.v=.2;
 double tx=0.,ty=0.,heading=1.5;
 for(int i=0;i<800;++i){auto cmd=turn.step({tx,ty},heading,.01,.5,1,.5,.15);
 tx+=cmd.v*.01*std::cos(heading);ty+=cmd.v*.01*std::sin(heading);heading+=cmd.w*.01;}
 assert(tx>1. && std::abs(ty)<.10); // Large heading error must not orbit the carrot.
 SpatialTracker curved;std::vector<SpatialSample> route;double arc=0.;
 auto add=[&](double x,double y,double k){Eigen::Vector3d p(x,y,.25);
 if(!route.empty())arc+=(p-route.back().p).head<2>().norm();route.push_back({p,arc/.5,arc,k});};
 for(int i=0;i<=100;++i)add(i*.01,0,0);
 for(int i=1;i<=100;++i){double theta=-M_PI/2+i*M_PI/200;add(1+.6*std::cos(theta),.6+.6*std::sin(theta),1/.6);}
 for(int i=1;i<=200;++i)add(1.6,.6+i*.01,0);
 curved.setPath(route);Eigen::Vector2d pose(0,0);double yaw=0,max_error=0;
 for(int i=0;i<2000;++i){auto cmd=curved.step(pose,yaw,.01,.5,1,.5,.15);
 pose+=Eigen::Vector2d(std::cos(yaw),std::sin(yaw))*cmd.v*.01;yaw+=cmd.w*.01;max_error=std::max(max_error,cmd.error);}
 assert((pose-route.back().p.head<2>()).norm()<.16);assert(max_error<.08);
 // The longer, filtered preview must still negotiate the same 90-degree bend.
 SpatialTracker filtered;filtered.lookahead_base=.28;filtered.lookahead_time=.8;
 filtered.heading_deadband=.025;filtered.yaw_response_time=.15;filtered.yaw_acceleration=1.2;
 filtered.setPath(route);pose.setZero();yaw=0.;double filtered_error=0.;
 for(int i=0;i<2400;++i){auto cmd=filtered.step(pose,yaw,.01,.5,1.,.5,.15);
 pose+=Eigen::Vector2d(std::cos(yaw),std::sin(yaw))*cmd.v*.01;yaw+=cmd.w*.01;
 filtered_error=std::max(filtered_error,cmd.error);}
 assert((pose-route.back().p.head<2>()).norm()<.16);assert(filtered_error<.15);
 // Persistent quarter-speed risk must converge to a useful speed cap,
 // rather than repeatedly scaling retained velocity toward zero.
 double retained=0.;
 for(int i=0;i<200;++i) {
   SpatialCommand nominal;nominal.v=std::min(.5,retained+.005);nominal.w=2*nominal.v;
   auto limited=limitSpatialRisk(nominal,.25,.5);
   assert(limited.v<=.125+1e-12);assert(std::abs(limited.w-2*limited.v)<1e-12);
   retained=limited.v;
 }
 assert(std::abs(retained-.125)<1e-12);
 SpatialCommand moving;moving.v=.3;moving.w=.6;
 auto risk_stop=limitSpatialRisk(moving,0.,.5);assert(risk_stop.v==0 && risk_stop.w==0);
 // Compare the same straight guidance with 8 mm alternating position noise.
 SpatialTracker short_view,long_view;long_view.lookahead_base=.28;long_view.lookahead_time=.8;
 long_view.heading_deadband=.025;long_view.yaw_response_time=.15;long_view.yaw_acceleration=1.2;
 short_view.setPath(path);long_view.setPath(path);short_view.v=long_view.v=.3;
 double short_energy=0.,long_energy=0.;
 for(int i=0;i<500;++i) {
   Eigen::Vector2d sample(.003*i,.008*std::sin(i*.45));
   auto a=short_view.step(sample,0.,.01,.3,1.,.5,.15);
   auto b=long_view.step(sample,0.,.01,.3,1.,.5,.15);
   short_energy+=a.w*a.w;long_energy+=b.w*b.w;
 }
 assert(long_energy<short_energy*.5);
 // Endpoint steering keeps the existing preview distance instead of amplifying
 // a 7 cm lateral error at a target only a few centimetres ahead.
 std::vector<SpatialSample> short_path;
 for(int i=0;i<=20;++i)short_path.push_back({{i*.01,0,.25},i*.02,i*.01,0.});
 for(double x:{0.,.10,.16}) {
   SpatialTracker ending;ending.lookahead_base=.28;ending.lookahead_time=.8;
   ending.setPath(short_path);ending.v=.1;
   auto cmd=ending.step({x,.07},0.,.01,.3,.6,.3,.08);
   assert(cmd.extrapolated_carrot && cmd.carrot.x()>.2);
   assert(std::abs(cmd.raw_w)<.15);
   assert(cmd.phase<short_path.back().t); // virtual aim does not complete a task
 }
 // Ending on a curve must still execute the turn; no fixed-yaw terminal lock.
 SpatialTracker corner_end;corner_end.lookahead_base=.28;corner_end.lookahead_time=.8;
 auto ending_curve=route;ending_curve.resize(201);corner_end.setPath(ending_curve);
 pose.setZero();yaw=0.;
 for(int i=0;i<1800;++i){auto cmd=corner_end.step(pose,yaw,.01,.5,1.,.5,.15);
   pose+=Eigen::Vector2d(std::cos(yaw),std::sin(yaw))*cmd.v*.01;yaw+=cmd.w*.01;}
 assert((pose-ending_curve.back().p.head<2>()).norm()<.16 && yaw>1.);
 // Emergency stop snapshots must not become point-pursuit targets when
 // residual inertia moves the body 40 cm beyond the recorded stop point.
 for(double heading:{-2.5,0.,2.5}) {
   SpatialTracker hold;hold.v=.3;hold.w=.4;
   hold.setPath({{{1.,-.1,.2},0.,0.,0.},{{1.,-.1,.2},3.,0.,0.}});
   auto cmd=hold.step({1.4,-.15},heading,.01,.3,.6,.3,.08);
   assert(cmd.v==0. && cmd.w==0. && cmd.raw_w==0. && cmd.yaw_error==0.);
 }
 // Height-only references need temporal progress even while planar arc is zero.
 SpatialTracker vertical;vertical.setPath({{{0,0,.32},0.,0.,0.},{{0,0,.15},3.,0.,0.}});
 double phase=0.;
 for(int i=0;i<350;++i) {
   auto cmd=vertical.step({.03,-.02},1.,.01,.3,.6,.3,.08);
   assert(cmd.v==0. && cmd.w==0. && cmd.phase>=phase);phase=cmd.phase;
 }
 assert(std::abs(phase-3.)<1e-9);
 // A stopped position-only endpoint must not rotate toward a noisy/behind carrot.
 for(double heading:{-.8,0.,.8,2.8}) {
   SpatialTracker endpoint;endpoint.setPath({{{0,0,.25},0,0,0},{{.1,0,.25},1,.1,0}});
   auto cmd=endpoint.step({.11,.015},heading,.01,.3,.6,.3,.08);
   assert(cmd.v==0. && cmd.raw_w==0. && cmd.w==0.);
 }
 // Below alignment threshold, pure-pursuit yaw is proportional to actual v.
 SpatialTracker crawling;crawling.setPath(path);
 auto crawl=crawling.step({0,0},.8,.01,.3,.6,.3,.08);
 assert(std::abs(crawl.raw_w)<=2*crawl.v/.10+1e-9);
 // Explicit alignment far from the goal remains available from complete rest.
 SpatialTracker reverse;reverse.setPath(path);
 auto align=reverse.step({0,0},2.8,.01,.3,.6,.3,.08);
 assert(align.v==0. && align.raw_w<-.5);
 std::cout<<"Curved tracking maximum error="<<max_error<<" m\n";
 std::cout<<"PASS: bounded commands, retained speed on replanning, obstacle-preserving shortcuts\n";
}

void verifyVoxelBoundaryVisibility() {
  const Eigen::Vector3d a(.001,.001,.25),b(.0965,.0952,.25);
  auto free=[](const Eigen::Vector3d& p,double) {
    return !(int(std::floor(p.x()/.05))==1 && int(std::floor(p.y()/.05))==0);
  };
  // A sub-millimetre occupied interval lies between regular samples, even
  // with their midpoint subdivision. It must still invalidate visibility.
  assert(haven_planner::gridAwareWheelSegmentFree(a,b,0.,.02,free));
  assert(!haven_planner::gridAwareWheelSegmentFree(a,b,0.,.02,free,.05));
  std::vector<Eigen::Vector3d> path{a,{.001,.075,.25},b};
  auto result=haven_planner::shortcutWheelPath(path,.02,free,.05);
  assert(result.size()>=3u);
  for(size_t i=1;i<result.size();++i)
    assert(haven_planner::gridAwareWheelSegmentFree(result[i-1],result[i],
        std::atan2(result[i].y()-result[i-1].y(),result[i].x()-result[i-1].x()),.02,free,.05));
}

void verifyPolylineCompaction() {
  std::vector<Eigen::Vector3d> raw{{0,0,.25},{0,0,.25},{.1,0,.25},{.2,0,.25},{.2,.1,.25},{.2,.1,.30}};
  const auto compact=haven_planner::compactWheelPolyline(raw);
  assert(compact.size()==4u);
  assert((compact[1]-Eigen::Vector3d(.2,0,.25)).norm()<1e-12);
  assert((compact[2]-Eigen::Vector3d(.2,.1,.25)).norm()<1e-12);
  assert((compact.back()-raw.back()).norm()<1e-12);
}
