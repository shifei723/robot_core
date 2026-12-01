#include "onboard_detector/groundSurface.h"
#include <iostream>
#include <stdexcept>
#include <random>
using onboardDetector::GroundSurface;
using onboardDetector::GroundSurfaceOptions;
using Eigen::Vector3d;
void check(bool condition,const char* message){if(!condition)throw std::runtime_error(message);}
std::vector<Vector3d> floorCloud(double z=0.,double slope=0.){
 std::vector<Vector3d> out;
 for(int x=-12;x<=12;++x)for(int y=-12;y<=12;++y)out.emplace_back(x*.08,y*.08,z+slope*x*.08);
 return out;
}
int main(){
 try{
  GroundSurface model;
  check(!model.isGround(Vector3d(0,0,0)),"no prior must preserve points");
  model.update(floorCloud());
  check(model.isGround(Vector3d(.12,.15,.015)),"flat ground must be removed");
  check(!model.isGround(Vector3d(.12,.15,.08)),"8cm foot/obstacle must remain");
  check(!model.isGround(Vector3d(.12,.15,.5)),"body must remain");
  check(!model.isGround(Vector3d(.12,.15,-.2)),"not a one-sided height cutoff");
  check(!model.isGround(Vector3d(3,0,0)),"unknown area must remain");
  const auto cache=model.cacheCount();
  model.isGround(Vector3d(.12,.15,.015));check(model.cacheCount()==cache,"cache reused");
  model.update(floorCloud(.3));check(!model.isGround(Vector3d(.12,.15,0)),"map replacement must invalidate cache");
  check(model.isGround(Vector3d(.12,.15,.3)),"updated floor accepted");
  model.update(floorCloud(0,std::tan(18.*3.141592653589793/180.)));
  check(model.isGround(Vector3d(.3,.15,.3*std::tan(18.*3.141592653589793/180.))),"18 degree slope must work");
  check(!model.isGround(Vector3d(.3,.15,.5)),"ramp body must remain");
  auto lower=floorCloud();auto upper=floorCloud(.3);lower.insert(lower.end(),upper.begin(),upper.end());model.update(lower);
  check(model.isGround(Vector3d(.12,.15,0)),"lower layered floor");
  check(model.isGround(Vector3d(.12,.15,.3)),"upper layered floor");
  check(!model.isGround(Vector3d(.12,.15,.15)),"between floors is not ground");
  std::vector<Vector3d> step;
  for(int x=-12;x<=12;++x)for(int y=-12;y<=12;++y)step.emplace_back(x*.08,y*.08,x<0?0.:.25);
  model.update(step);check(model.isGround(Vector3d(-.25,.15,0)),"low step tread");
  check(model.isGround(Vector3d(.25,.15,.25)),"high step tread");
  check(!model.isGround(Vector3d(0,.15,.125)),"vertical step riser must remain");
  std::vector<Vector3d> vertical;
  for(int y=-12;y<=12;++y)for(int z=-12;z<=12;++z)vertical.emplace_back(0,y*.08,z*.08);
  model.update(vertical);check(!model.isGround(Vector3d(0,.15,.1)),"vertical surface cannot become ground");
  auto outliers=floorCloud();std::mt19937 rng(9);std::uniform_real_distribution<double> random(-1.,1.);
  for(int i=0;i<100;++i)outliers.emplace_back(random(rng),random(rng),random(rng));
  model.update(outliers);
  check(model.isGround(Vector3d(.12,.15,0)),"robust against outliers");
  std::vector<Vector3d> hole;
  for(const auto& p:floorCloud())if(p.head<2>().norm()>.4)hole.push_back(p);
  model.update(hole);
  check(!model.isGround(Vector3d(0,0,0)),"no extrapolation across unobserved hole");
  model.update(floorCloud());Eigen::Matrix3d R=Eigen::AngleAxisd(1.5707963267948966,Vector3d::UnitZ()).toRotationMatrix();
  Vector3d t(.1,-.1,.7);
  check(model.isGround(R*Vector3d(.2,.1,-.7)+t),"map/world translation and rotation");
  check(!model.isGround(R*Vector3d(.2,.1,-.4)+t),"transformed above-ground target retained");
  model.update({Vector3d(0,0,0),Vector3d(.1,0,0)});check(!model.isGround(Vector3d(0,0,0)),"sparse prior must not remove points");
  bool invalid=false;try{GroundSurfaceOptions bad;bad.distance=0.;GroundSurface test(bad);}catch(const std::invalid_argument&){invalid=true;}
  check(invalid,"invalid settings rejected");
  std::cout<<"PASS: flat, feet/body, unknown, cache, replacement, ramp, layered floors, step riser, vertical, outliers, holes, transforms, sparse/invalid\n";
 }catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<"\n";return 1;}
}
