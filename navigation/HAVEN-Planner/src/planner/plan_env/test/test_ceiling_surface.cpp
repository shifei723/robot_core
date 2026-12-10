#include <gtest/gtest.h>
#include <plan_env/grid_map.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <thread>

TEST(CeilingSurface, MeasuredBoundsArePublishedAndVoxelOnlyHitsStayConservative) {
  rclcpp::init(0,nullptr);
  rclcpp::NodeOptions options;options.parameter_overrides({
    {"grid_map.sensor_type",std::string("lidar")},{"grid_map.cloud_is_world",true},
    {"grid_map.static_prior_enabled",true},{"grid_map.resolution",.05},
    {"grid_map.subvoxel_ceiling_enabled",true},{"grid_map.ceiling_surface_margin",.01},
    {"grid_map.sliding_map_size_x",4.},{"grid_map.sliding_map_size_y",4.},{"grid_map.sliding_map_size_z",2.},
    {"grid_map.local_update_range_x",3.},{"grid_map.local_update_range_y",3.},{"grid_map.local_update_range_z",2.},
    {"grid_map.obstacles_inflation_z_down",.328},{"grid_map.obstacles_inflation_z_up",.05},
    {"grid_map.vis_height",2.},{"grid_map.world_bound_enable",false},{"grid_map.max_ray_length",4.},
    {"grid_map.double_cylinder_radius",.05},{"grid_map.double_cylinder_offset",0.},
    {"grid_map.height_min",.1722},{"grid_map.height_max",.4},{"grid_map.body_top_offset",.328},{"grid_map.ceiling_margin",.05},
    {"grid_map.p_hit",.85},{"grid_map.p_miss",.3},{"grid_map.p_min",.12},{"grid_map.p_max",.98},{"grid_map.p_occ",.8},
    {"grid_map.skip_pixel",2},{"grid_map.depth_filter_margin",0}
  });
  auto node=std::make_shared<rclcpp::Node>("surface_bound_test",options);GridMap map;map.initMap(node.get());
  auto pose=node->create_publisher<nav_msgs::msg::Odometry>("sensor_pose",rclcpp::SensorDataQoS());
  auto cloud=node->create_publisher<sensor_msgs::msg::PointCloud2>("cloud",rclcpp::SensorDataQoS());
  auto prior=node->create_publisher<sensor_msgs::msg::PointCloud2>("/dynamic_obstacles/static_prior",rclcpp::QoS(1).transient_local());
  double published=0.;
  auto sub=node->create_subscription<sensor_msgs::msg::PointCloud2>("grid_map/occupancy",rclcpp::SensorDataQoS(),[&](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){
    bool field=false;for(const auto& f:msg->fields)if(f.name=="ceiling_lower_z")field=true;
    EXPECT_TRUE(field);if(!field)return;
    sensor_msgs::PointCloud2ConstIterator<float> z(*msg,"z"),lower(*msg,"ceiling_lower_z");
    for(;z!=z.end();++z,++lower)if(std::abs(*z-.575)<1e-5)published=*lower;
  });
  auto spin=[&](int count){for(int i=0;i<count;++i){rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(10));}};
  auto message=[&](const Eigen::Vector3d& p){
    sensor_msgs::msg::PointCloud2 m;m.header.frame_id="world";m.header.stamp=node->now();
    sensor_msgs::PointCloud2Modifier mod(m);mod.setPointCloud2FieldsByString(1,"xyz");mod.resize(1);
    sensor_msgs::PointCloud2Iterator<float> x(m,"x"),y(m,"y"),z(m,"z");*x=p.x();*y=p.y();*z=p.z();return m;
  };
  spin(25);
  const Eigen::Vector3d sample(.713,.013,.599922);
  for(int i=0;i<8;++i){nav_msgs::msg::Odometry p;p.header.stamp=node->now();p.header.frame_id="world";p.pose.pose.orientation.w=1.;p.pose.pose.position.z=.3;pose->publish(p);spin(2);cloud->publish(message(sample));spin(6);}
  ASSERT_EQ(map.getOccupancy(sample),1);
  bool verified=true;
  const double bound=map.queryCeilingHeight({sample.x(),sample.y(),.1722},0,&verified,0.,0.);
  EXPECT_NEAR(bound,.589922,2e-6);
  EXPECT_FALSE(verified)<<"a refined hit must not fabricate unknown-space evidence";
  EXPECT_NEAR(published,bound,2e-6)<<"controller receives the same certificate";
  EXPECT_EQ(map.getInflateOccupancyAdaptive({sample.x(),sample.y(),.23},0),1)
    <<"known live hit must constrain search even when other space is unknown";
  // The fallback must not reintroduce coarse vertical inflation after the
  // measured surface has already certified overhead clearance.
  map.beginClearanceBatch();
  EXPECT_EQ(map.getInflateOccupancy({sample.x(),sample.y(),.20},0),0);
  EXPECT_EQ(map.getInflateOccupancy({sample.x(),sample.y(),.22},0),1);
  map.endClearanceBatch();
  map.beginClearanceBatch();
  EXPECT_NEAR(map.queryCeilingHeight({sample.x(),sample.y(),.2},0,nullptr,0.,0.),bound,1e-9);
  map.endClearanceBatch();
  map.setOccupancy(sample,1); // Manual volumetric hit has no measured surface.
  EXPECT_NEAR(map.queryCeilingHeight({sample.x(),sample.y(),.2},0,nullptr,0.,0.),.55,1e-9);
  EXPECT_EQ(map.getInflateOccupancy({sample.x(),sample.y(),.20},0),1);
  map.setOccupancy(sample,0);
  EXPECT_TRUE(std::isinf(map.queryCeilingHeight({sample.x(),sample.y(),.2},0,nullptr,0.,0.)));
  // Clearing and reuse must not carry a previous surface into a new obstacle.
  const Eigen::Vector3d low(.713,.013,.551);
  for(int i=0;i<8;++i){cloud->publish(message(low));spin(6);}
  EXPECT_NEAR(map.queryCeilingHeight({sample.x(),sample.y(),.2},0,nullptr,0.,0.),.541,2e-6);
  map.resetBuffer();
  EXPECT_TRUE(std::isinf(map.queryCeilingHeight({sample.x(),sample.y(),.2},0,nullptr,0.,0.)));
  prior->publish(message(sample));spin(15);
  EXPECT_NEAR(map.queryCeilingHeight({sample.x(),sample.y(),.2},0,nullptr,0.,0.),.589922,2e-6)
    <<"prebuilt and live surfaces use the same lower-bound definition";
  // The same cached cloud must be reclassified after the ground reference moves.
  map.setGroundZ(.6);
  prior->publish(message(sample));spin(10);
  map.setGroundZ(0.);
  EXPECT_TRUE(std::isinf(map.queryCeilingHeight({sample.x(),sample.y(),.2},0,nullptr,0.,0.)))
    <<"old prior voxels survived reclassification against a new ground height";
  prior->publish(message(sample));spin(10);
  EXPECT_NEAR(map.queryCeilingHeight({sample.x(),sample.y(),.2},0,nullptr,0.,0.),.589922,2e-6);
  // A prior confidence bound can sit just below a voxel boundary while a
  // slightly lower live return lies in the prior's raw surface cell. That
  // cell must still be scanned, rather than stopping at the prior bound.
  prior->publish(message({sample.x(),sample.y(),.51}));spin(10);
  for(int i=0;i<8;++i){cloud->publish(message({sample.x(),sample.y(),.505}));spin(6);}
  EXPECT_NEAR(map.queryCeilingHeight({sample.x(),sample.y(),.2},0,nullptr,0.,0.),.495,2e-6);
  // Float32 FK + Float64 odometry must not admit the ground voxel into
  // the ceiling scan when their subtraction leaves a tiny negative residual.
  map.resetBuffer();
  auto empty=message(sample);sensor_msgs::PointCloud2Modifier(empty).resize(0);
  empty.header.stamp=node->now();prior->publish(empty);spin(10);
  map.setOccupancy({.713,.013,.013},1);
  for(double ground:{-1e-8,-.005,.005}) {
    map.setGroundZ(ground);
    map.beginClearanceBatch();
    EXPECT_TRUE(std::isinf(map.queryCeilingHeight({.713,.013,.2},0,nullptr,0.,0.)))<<ground;
    map.endClearanceBatch();
  }
  map.setGroundZ(-1e-8);
  // Real low obstacles above the excluded ground layer still block passage.
  map.setOccupancy({.713,.013,.075},1);
  EXPECT_NEAR(map.queryCeilingHeight({.713,.013,.2},0,nullptr,0.,0.),.05,1e-9);
  node.reset();rclcpp::shutdown();
}
