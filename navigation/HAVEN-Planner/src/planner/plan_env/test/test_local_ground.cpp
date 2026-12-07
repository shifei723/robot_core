#include <gtest/gtest.h>
#include <plan_env/local_ground.hpp>
using namespace haven_planner::ground;
static std::vector<Eigen::Vector3d> floorPoints(double slope=0,double offset=0) {
  std::vector<Eigen::Vector3d> p;
  for(int x=-10;x<=10;++x)for(int y=-10;y<=10;++y)
    p.emplace_back(x*.11,y*.11,offset+slope*x*.11);
  return p;
}
TEST(LocalGround, FlatTiltedAndCommonTranslation) {
  for(double slope:{0.,.08})for(double z:{0.,-1.5}) {
    auto p=floorPoints(slope,z);auto r=classify(p,p.size(),{0,0,z+.7},z,4.,Config{});
    ASSERT_TRUE(r.plane.valid)<<r.reason;EXPECT_EQ(r.ground_count,p.size());
    EXPECT_NEAR(r.plane.height(.5,0),z+slope*.5,1e-6);
  }
}
TEST(LocalGround, CurbsWallsAndOverheadRemainObstacles) {
  auto p=floorPoints();const auto floor_count=p.size();
  // Dense low curb, wall, overhanging beam. No invented rays behind them.
  for(int i=0;i<30;++i){p.emplace_back(.5,i*.01,.06);p.emplace_back(.8,i*.01,.3);p.emplace_back(.2,i*.01,.55);}
  auto r=classify(p,p.size(),{0,0,.7},0,4.,Config{});
  ASSERT_TRUE(r.plane.valid)<<r.reason;EXPECT_EQ(r.ground_count,floor_count);
  for(size_t i=floor_count;i<p.size();++i)EXPECT_EQ(r.ground[i],0);
}
TEST(LocalGround, MissingFloorWrongHeightAndNarrowSupportReject) {
  for(auto p:{floorPoints(0,.10),floorPoints(.5,0)}) {
    auto r=classify(p,p.size(),{0,0,.7},0,4.,Config{});EXPECT_FALSE(r.plane.valid);EXPECT_EQ(r.ground_count,0u);
  }
  auto p=floorPoints();for(auto& v:p)v.y()*=.01;
  auto r=classify(p,p.size(),{0,0,.7},0,4.,Config{});EXPECT_FALSE(r.plane.valid);
}
TEST(LocalGround, RaisedDominantSurfaceCannotSwallowLowerFloor) {
  auto p=floorPoints(0,.03);
  for(int i=0;i<25;++i)p.emplace_back(-1.6+i*.11,-1.6,0.);
  auto r=classify(p,p.size(),{0,0,.7},0,4.,Config{});
  EXPECT_FALSE(r.plane.valid);EXPECT_EQ(r.ground_count,0u);
}
TEST(LocalGround, InvalidAndBeyondRangeReturnsDoNotSeedFloor) {
  auto p=floorPoints();for(auto& v:p)v.x()+=10;
  p.emplace_back(NAN,0,0);auto r=classify(p,p.size(),{0,0,.7},0,4.,Config{});
  EXPECT_FALSE(r.plane.valid);EXPECT_EQ(r.ground_count,0u);
  Config c;c.distance=NAN;EXPECT_FALSE(classify({},0,{0,0,.7},0,4.,c).plane.valid);
}
TEST(LocalGround, ActualObstacleHitWinsMixedVoxel) {
  EXPECT_TRUE(occupiedVote(1,100,true));EXPECT_FALSE(occupiedVote(0,100,true));
  EXPECT_FALSE(occupiedVote(1,100,false));EXPECT_TRUE(occupiedVote(2,3,false));
}

TEST(LocalGround, SmallDepthNoiseKeepsGroundModel) {
  auto p=floorPoints(.06);
  for(size_t i=0;i<p.size();++i)p[i].z()+=.003*std::sin(i*1.73);
  auto r=classify(p,p.size(),{0,0,.7},0,4.,Config{});
  ASSERT_TRUE(r.plane.valid)<<r.reason;EXPECT_GT(r.ground_count,p.size()*9/10);
}
