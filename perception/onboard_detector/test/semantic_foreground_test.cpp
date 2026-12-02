#include "onboard_detector/semanticForeground.h"
#include <iostream>
#include <Eigen/Geometry>
#include <stdexcept>
using namespace onboardDetector;
void check(bool b,const char* text){if(!b)throw std::runtime_error(text);}
int main(){
 std::vector<Eigen::Vector3d> p;
 for(int y=-8;y<=8;++y)for(int x=-2;x<=2;++x)p.emplace_back(x*.1,y*.1,2.);
 const size_t body=p.size();
 for(int y=-10;y<=10;++y)for(int x=-10;x<=10;++x)p.emplace_back(x*.1,y*.1,4.);
 ForegroundConfig c;std::vector<bool> claimed;SemanticRoi roi{200,200,80,180,1.};
 auto run=[&](const std::vector<SemanticRoi>& r,const Eigen::Matrix4d& tf){return extractSemanticForeground(p,tf,200,200,200,200,r,c,claimed);};
 auto groups=run({roi},Eigen::Matrix4d::Identity());check(groups.size()==1,"foreground missing");
 check(groups[0].indices.size()>50,"torso fragmented");
 for(size_t i:groups[0].indices)check(i<body,"background swallowed");
 for(size_t i=body;i<p.size();++i)check(!claimed[i],"unrelated background deleted");
 check(run({},Eigen::Matrix4d::Identity()).empty(),"missing semantics invented a cluster");
 for(bool b:claimed)check(!b,"fallback removed raw points");
 groups=run({roi,roi},Eigen::Matrix4d::Identity());check(groups.size()==1,"duplicate semantic boxes duplicated target");
 // A current cloud hidden behind an occluder must not be generated from a seed.
 SemanticRoi stale=roi;stale.predicted_only=true;stale.preferred_depth=1.;
 check(run({stale},Eigen::Matrix4d::Identity()).empty(),"occlusion seed latched wrong depth");
 const auto original=p;Eigen::Matrix4d world=Eigen::Matrix4d::Identity();
 world.block<3,3>(0,0)=Eigen::AngleAxisd(.6,Eigen::Vector3d::UnitZ()).toRotationMatrix();world.block<3,1>(0,3)=Eigen::Vector3d(2,3,.5);
 for(auto& v:p)v=world.block<3,3>(0,0)*v+world.block<3,1>(0,3);
 check(run({roi},world.inverse()).size()==1,"world/color transform mismatch");
 p=original;
 for(auto& v:p)v.z()=std::numeric_limits<double>::quiet_NaN();check(run({roi},Eigen::Matrix4d::Identity()).empty(),"invalid depth accepted");
 std::cout<<"PASS depth modes, background conservation, fallback, duplicates, occlusion and frame transform\n";
}
