#include <gtest/gtest.h>
#include <plan_manage/height_cloud.hpp>
#include <plan_manage/height_safety.hpp>
TEST(HeightCloud, OptionalSurfaceFieldPreservesXYZAndLegacyFallback) {
  using namespace haven_planner;
  sensor_msgs::msg::PointCloud2 msg;
  sensor_msgs::PointCloud2Modifier mod(msg);
  mod.setPointCloud2Fields(4,"x",1,sensor_msgs::msg::PointField::FLOAT32,
    "y",1,sensor_msgs::msg::PointField::FLOAT32,"z",1,sensor_msgs::msg::PointField::FLOAT32,
    "ceiling_lower_z",1,sensor_msgs::msg::PointField::FLOAT32);mod.resize(2);
  sensor_msgs::PointCloud2Iterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z"),lower(msg,"ceiling_lower_z");
  *x=0;*y=0;*z=.575;*lower=.589922;++x;++y;++z;++lower;
  *x=10;*y=0;*z=.575;*lower=.3;
  HeightSafety safety;safety.margin=.05;
  Eigen::Vector3d origin(0,0,.1722);
  ASSERT_TRUE(readHeightCloud(msg,safety.occupied,safety.ceiling_lower_bounds,&origin,2.));
  ASSERT_EQ(safety.occupied.size(),1u);ASSERT_EQ(safety.ceiling_lower_bounds.size(),1u);
  EXPECT_NEAR(safety.occupied[0].z(),.575,1e-6);
  EXPECT_GT(safety.maxBaseHeight(origin,0),.1722);
  sensor_msgs::PointCloud2Modifier legacy(msg);legacy.setPointCloud2FieldsByString(1,"xyz");legacy.resize(1);
  sensor_msgs::PointCloud2Iterator<float> lx(msg,"x"),ly(msg,"y"),lz(msg,"z");*lx=0;*ly=0;*lz=.575;
  ASSERT_TRUE(readHeightCloud(msg,safety.occupied,safety.ceiling_lower_bounds));
  EXPECT_TRUE(safety.ceiling_lower_bounds.empty());
  EXPECT_LT(safety.maxBaseHeight(origin,0),.1722);
}
