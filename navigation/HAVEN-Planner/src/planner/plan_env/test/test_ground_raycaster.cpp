#include <gtest/gtest.h>
#include <plan_env/raycast.h>
#include <limits>
static void checkRay(const Eigen::Vector3d& a,const Eigen::Vector3d& b) {
  RayCaster caster;caster.setInput(a,b);
  const Eigen::Vector3i lo=a.cwiseMin(b).array().floor().cast<int>(),hi=a.cwiseMax(b).array().floor().cast<int>();
  const int bound=(hi-lo).sum();Eigen::Vector3d p;int count=0;
  while(caster.step(p)) {
    ASSERT_LE(++count,bound)<<"ray traversal must terminate at its endpoint";
    for(int axis=0;axis<3;++axis){EXPECT_GE(p[axis],lo[axis]);EXPECT_LE(p[axis],hi[axis]);}
  }
  EXPECT_EQ(count,bound);
}
TEST(GroundRaycaster, DownwardRgbdRaysCannotOvershootCameraVoxel) {
  for(int u=8;u<64;++u)for(int v=0;v<48;++v){
    const double d=std::round(800./(1.-.08*(u-32.)/60.))/1000.;
    checkRay(Eigen::Vector3d(-(u-32.)/60.*d,(v-24.)/60.*d,.6-d)/.05,Eigen::Vector3d(0,0,.6)/.05);
  }
}
TEST(GroundRaycaster, AxialCornerNegativeAndSameCellSegments) {
  for(const auto& a:std::vector<Eigen::Vector3d>{{0,0,0},{1.,2.,3.},{-.01,-3.,4.1},{2.99,2.01,-.01}})
    for(const auto& b:std::vector<Eigen::Vector3d>{{0,0,0},{0,0,12},{-2,-2,-2},{2.01,2.99,-.99}})checkRay(a,b);
}
TEST(GroundRaycaster, InvalidInputDoesNotLeaveAnActiveRay) {
  RayCaster caster;Eigen::Vector3d p;
  EXPECT_FALSE(caster.setInput({NAN,0,0},{1,1,1}));EXPECT_FALSE(caster.step(p));
  EXPECT_FALSE(caster.setInput({0,0,0},{1e30,0,0}));EXPECT_FALSE(caster.step(p));
}
