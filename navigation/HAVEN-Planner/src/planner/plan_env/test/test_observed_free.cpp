#include <gtest/gtest.h>
#include <plan_env/grid_map.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <thread>
TEST(ObservedFree, BoundedObservedColumnNeverClearsHitsOrUnseenNeighbour) {
 rclcpp::init(0,nullptr);
 rclcpp::NodeOptions o;o.parameter_overrides({
  {"grid_map.observed_free_enabled",true},{"grid_map.observed_free_timeout",.5},
  {"grid_map.static_prior_enabled",true},{"grid_map.resolution",.05},
  {"grid_map.sliding_map_size_x",4.},{"grid_map.sliding_map_size_y",4.},{"grid_map.sliding_map_size_z",2.},
  {"grid_map.world_bound_enable",false},{"grid_map.skip_pixel",2},{"grid_map.depth_filter_margin",0},
  {"grid_map.p_hit",.85},{"grid_map.p_miss",.3},{"grid_map.p_min",.12},{"grid_map.p_max",.98},{"grid_map.p_occ",.8}});
 auto node=std::make_shared<rclcpp::Node>("observed_free_test",o);GridMap map;map.initMap(node.get());
 auto pub=node->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/observed_free",rclcpp::QoS(1).transient_local());
 auto prior=node->create_publisher<sensor_msgs::msg::PointCloud2>("/dynamic_obstacles/static_prior",rclcpp::QoS(1).transient_local());
 auto spin=[&](int n){for(int i=0;i<n;++i){rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(10));}};
 auto cloud=[&](const std::vector<Eigen::Vector3d>& p,const std::string& frame="world") {
  sensor_msgs::msg::PointCloud2 m;m.header.frame_id=frame;m.header.stamp=node->now();sensor_msgs::PointCloud2Modifier mod(m);mod.setPointCloud2FieldsByString(1,"xyz");mod.resize(p.size());
  sensor_msgs::PointCloud2Iterator<float> x(m,"x"),y(m,"y"),z(m,"z");for(auto& q:p){*x=q.x();*y=q.y();*z=q.z();++x;++y;++z;}return m;
 };
 spin(20);prior->publish(cloud({{.013,.013,.56}}));spin(8);
 // Exact batch reuse must match uncached scans for occupied, unknown and
 // observed-free columns; Z, yaw, radius and two-cylinder offsets vary.
 auto compare_batch=[&]() {
   std::vector<std::tuple<Eigen::Vector3d,double,double,double,double,bool>> cases;
   for(double x:{.013,.083,.233})for(double z:{.18,.28})
     for(double yaw:{0.,.7})for(double radius:{.0,.08,.13})for(double offset:{0.,.05}) {
       Eigen::Vector3d q(x,.013,z);bool verified=false;
       double value=map.queryCeilingHeight(q,yaw,&verified,radius,offset);
       cases.emplace_back(q,yaw,radius,offset,value,verified);
     }
   map.beginClearanceBatch();
   for(const auto& c:cases) {
     bool verified=false;
     EXPECT_EQ(map.queryCeilingHeight(std::get<0>(c),std::get<1>(c),&verified,std::get<2>(c),std::get<3>(c)),std::get<4>(c));
     EXPECT_EQ(verified,std::get<5>(c));
   }
   map.endClearanceBatch();
 };
 compare_batch();
 // The single-cylinder footprint must have identical clearance at every yaw.
 // Asymmetric prior data and sub-voxel query positions expose rotating-stencil
 // aliasing; unknown-space certification must also remain yaw invariant.
 for(double radius:{.08,.13,.43})for(double x:{.023,.083,.133}) {
   const Eigen::Vector3d q(x,.093,.28);bool base_verified=false;
   const double ceiling=map.queryCeilingHeight(q,0.,&base_verified,radius,0.);
   for(double yaw:{.13,.7,1.1,2.6}) {
     bool rotated_verified=false;
     EXPECT_EQ(map.queryCeilingHeight(q,yaw,&rotated_verified,radius,0.),ceiling);
     EXPECT_EQ(rotated_verified,base_verified);
   }
 }
 bool verified=true;map.queryCeilingHeight({.013,.013,.28},0,&verified,0.,0.);EXPECT_FALSE(verified);
 std::vector<Eigen::Vector3d> p;for(int i=1;i<=11;++i)p.emplace_back(.013,.013,i*.05+.025);
 // Observe a disk only up to the lowest prior ceiling. Unknown air above it
 // in neighbouring columns must not invalidate a robot entirely below it.
 p.clear();for(int x=-2;x<=2;++x)for(int y=-2;y<=2;++y)for(int z=1;z<=10;++z)
  p.emplace_back(x*.05+.013,y*.05+.013,z*.05+.025);
 pub->publish(cloud(p));spin(8);
 EXPECT_NEAR(map.queryCeilingHeight({.013,.013,.28},0,&verified,.08,0.),.55,1e-8);
 EXPECT_TRUE(verified)<<"unknown volume above the global lowest ceiling is irrelevant";
 compare_batch();
 EXPECT_NEAR(map.queryCeilingHeight({.013,.013,.28},0,&verified,0.,0.),.55,1e-8);EXPECT_TRUE(verified);
 EXPECT_FALSE(map.isUnknown(Eigen::Vector3d(.013,.013,.225)));
 EXPECT_EQ(map.getOccupancy(Eigen::Vector3d(.013,.013,.56)),1)<<"prior hit dominates free evidence";
 map.queryCeilingHeight({.213,.013,.28},0,&verified,0.,0.);EXPECT_FALSE(verified)<<"neighbour was never observed";
 map.setOccupancy(Eigen::Vector3d(.013,.013,.225),1);
 EXPECT_EQ(map.getOccupancy(Eigen::Vector3d(.013,.013,.225)),1);
 EXPECT_NEAR(map.queryCeilingHeight({.013,.013,.28},0,&verified,0.,0.),.2,1e-8)<<"live hit also dominates";
 map.setOccupancy(Eigen::Vector3d(.013,.013,.225),0);
 pub->publish(cloud({},"wrong_frame"));spin(5);
 map.queryCeilingHeight({.013,.013,.28},0,&verified,0.,0.);EXPECT_TRUE(verified);
 map.beginClearanceBatch();map.queryCeilingHeight({.013,.013,.28},0,&verified,0.,0.);EXPECT_TRUE(verified);
 spin(60);map.queryCeilingHeight({.013,.013,.28},0,&verified,0.,0.);EXPECT_FALSE(verified)<<"expired coordinate evidence must stop authorizing clearance";map.endClearanceBatch();
 pub->publish(cloud(p));spin(5);pub->publish(cloud({}));spin(5);
 map.queryCeilingHeight({.013,.013,.28},0,&verified,0.,0.);EXPECT_FALSE(verified);
 EXPECT_EQ(map.getOccupancy(Eigen::Vector3d(.013,.013,.56)),1);
 node.reset();rclcpp::shutdown();
}
