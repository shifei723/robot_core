#include <gtest/gtest.h>
#include <plan_env/grid_map.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <thread>
// Exercise the actual ROS -> raycasting -> occupancy-buffer path, not a mock.
TEST(GroundRaycast, FloorFreeObstacleOccupiedAndPriorProtected) {
  rclcpp::init(0,nullptr);
  for(bool enabled:{false,true}) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      {"grid_map.ground_filter_enabled",enabled},{"grid_map.sensor_type",std::string("lidar")},
      {"grid_map.cloud_is_world",true},{"grid_map.static_prior_enabled",true},
      {"grid_map.resolution",.05},{"grid_map.ground_height",-.2},
      {"grid_map.sliding_map_size_x",4.},{"grid_map.sliding_map_size_y",4.},{"grid_map.sliding_map_size_z",2.},
      {"grid_map.local_update_range_x",3.},{"grid_map.local_update_range_y",3.},{"grid_map.local_update_range_z",2.},
      {"grid_map.world_bound_enable",false},{"grid_map.p_hit",.85},{"grid_map.p_miss",.3},
      {"grid_map.p_min",.12},{"grid_map.p_max",.98},{"grid_map.p_occ",.8},
      {"grid_map.max_ray_length",4.},{"grid_map.skip_pixel",2},{"grid_map.depth_filter_margin",0}
    });
    auto node=std::make_shared<rclcpp::Node>(enabled?"ground_enabled_test":"ground_legacy_test",options);
    GridMap map;map.initMap(node.get());
    auto posepub=node->create_publisher<nav_msgs::msg::Odometry>("sensor_pose",rclcpp::SensorDataQoS());
    auto cloudpub=node->create_publisher<sensor_msgs::msg::PointCloud2>("cloud",rclcpp::SensorDataQoS());
    auto priorpub=node->create_publisher<sensor_msgs::msg::PointCloud2>("/dynamic_obstacles/static_prior",rclcpp::QoS(1).transient_local());
    auto spin=[&](int n){for(int i=0;i<n;++i){rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(10));}};
    auto cloud=[&](const std::vector<Eigen::Vector3d>& pts){
      sensor_msgs::msg::PointCloud2 msg;msg.header.frame_id="world";msg.header.stamp=node->now();
      sensor_msgs::PointCloud2Modifier mod(msg);mod.setPointCloud2FieldsByString(1,"xyz");mod.resize(pts.size());
      sensor_msgs::PointCloud2Iterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z");
      for(const auto& p:pts){*x=p.x();*y=p.y();*z=p.z();++x;++y;++z;}return msg;
    };
    spin(30);
    std::vector<Eigen::Vector3d> points;
    // Ground expected z=-.2, 4.6 degree slope: near-floor cells are above the global cutoff.
    for(int x=-10;x<=10;++x)for(int y=-10;y<=10;++y)
      points.emplace_back(x*.11+.013,y*.11+.013,-.2+.08*(x*.11+.013));
    const Eigen::Vector3d floor=points.back(), wall(.713,.013,.313), prior(.713,.413,.313);
    const Eigen::Vector3d curb(.123,.013,-.2+.08*.123+.025);
    points.push_back(wall); points.push_back(curb); priorpub->publish(cloud({prior}));
    for(int k=0;k<10;++k){
      nav_msgs::msg::Odometry pose;pose.header.frame_id="world";pose.header.stamp=node->now();pose.pose.pose.orientation.w=1.;pose.pose.pose.position.z=.6;
      posepub->publish(pose);spin(3);cloudpub->publish(cloud(points));spin(6);
    }
    EXPECT_EQ(map.getOccupancy(floor),enabled?0:1)<<"ground filter="<<enabled;
    EXPECT_FALSE(map.isUnknown(floor));
    bool clearance_verified=true;
    const double ceiling=map.queryCeilingHeight({floor.x(),floor.y(),.2},0,&clearance_verified,0.,0.);
    if(enabled) {
      EXPECT_TRUE(std::isinf(ceiling))<<"observed ground must not become a false ceiling";
      EXPECT_FALSE(clearance_verified)<<"the remaining unseen vertical column is still unverified";
    } else {
      EXPECT_LT(ceiling,-.1)<<"the legacy path incorrectly writes this tilted floor as occupied";
    }
    EXPECT_EQ(map.getOccupancy(wall),1);
    EXPECT_EQ(map.getOccupancy(curb),1)<<"a real hit must survive floor misses in the same voxel";
    EXPECT_EQ(map.getOccupancy(prior),1);
    EXPECT_TRUE(map.isUnknown(Eigen::Vector3d(-1.7,-1.7,1.1)))<<"unseen space must remain unknown";
    // Repeated free-space observations must not erase the immutable static prior.
    points.push_back(prior+(prior-Eigen::Vector3d(0,0,.6))*.2);
    for(int k=0;k<5;++k){cloudpub->publish(cloud(points));spin(5);}
    EXPECT_EQ(map.getOccupancy(prior),1);
    map.resetBuffer();EXPECT_EQ(map.getOccupancy(prior),1);
    // An unsupported frame must fall back to obstacle handling, never reuse an old plane.
    const Eigen::Vector3d isolated(-1.51,-1.51,.31);
    for(int k=0;k<6;++k){cloudpub->publish(cloud({isolated}));spin(5);}
    EXPECT_EQ(map.getOccupancy(isolated),1);
    node.reset();
  }
  rclcpp::shutdown();
}

TEST(GroundRaycast, PairedRgbdProjectionClearsOnlyMeasuredFloor) {
  rclcpp::init(0,nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    {"grid_map.ground_filter_enabled",true},{"grid_map.sensor_type",std::string("depth")},
    {"grid_map.resolution",.05},{"grid_map.ground_height",-.2},
    {"grid_map.sliding_map_size_x",4.},{"grid_map.sliding_map_size_y",4.},{"grid_map.sliding_map_size_z",2.},
    {"grid_map.world_bound_enable",false},{"grid_map.p_hit",.85},{"grid_map.p_miss",.3},
    {"grid_map.p_min",.12},{"grid_map.p_max",.98},{"grid_map.p_occ",.8},
    {"grid_map.max_ray_length",4.},{"grid_map.skip_pixel",1},{"grid_map.depth_filter_margin",0},
    {"grid_map.fx",60.},{"grid_map.fy",60.},{"grid_map.cx",32.},{"grid_map.cy",24.},
    {"grid_map.k_depth_scaling_factor",1000.},{"grid_map.depth_filter_mindist",.1},
    {"grid_map.depth_filter_maxdist",4.},{"grid_map.skip_invalid_depth",true},
    {"grid_map.need_extrinsic",false}
  });
  auto node=std::make_shared<rclcpp::Node>("ground_depth_test",options);
  GridMap map;map.initMap(node.get());
  auto imagepub=node->create_publisher<sensor_msgs::msg::Image>("depth",rclcpp::SensorDataQoS());
  auto posepub=node->create_publisher<nav_msgs::msg::Odometry>("sensor_pose",rclcpp::SensorDataQoS());
  size_t ground_count=0,obstacle_count=0;
  double measured_min_z=1e9, measured_max_z=-1e9;
  auto gsub=node->create_subscription<sensor_msgs::msg::PointCloud2>("grid_map/ground_points",rclcpp::SensorDataQoS(),[&](sensor_msgs::msg::PointCloud2::ConstSharedPtr p){ground_count=p->width*p->height;});
  auto osub=node->create_subscription<sensor_msgs::msg::PointCloud2>("grid_map/obstacle_points",rclcpp::SensorDataQoS(),[&](sensor_msgs::msg::PointCloud2::ConstSharedPtr p){obstacle_count=p->width*p->height;
    measured_min_z=1e9; measured_max_z=-1e9;
    for(sensor_msgs::PointCloud2ConstIterator<float> z(*p,"z");z!=z.end();++z) {
      measured_min_z=std::min(measured_min_z,double(*z));measured_max_z=std::max(measured_max_z,double(*z));
    }
  });
  auto spin=[&](int n){for(int i=0;i<n;++i){rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(10));}};
  spin(30);
  sensor_msgs::msg::Image img;img.header.frame_id="camera_optical";img.width=64;img.height=48;img.step=128;img.encoding="16UC1";img.data.resize(64*48*2);
  for(int v=0;v<48;++v)for(int u=0;u<64;++u){
    // Optical +Z points down, -X maps to world +X. Tilted floor z=-.2+.08*x.
    uint16_t depth=static_cast<uint16_t>(std::round(800./(1.-.08*(u-32.)/60.)));
    if(u<8)depth=0; // Invalid depth must neither fit a floor nor clear a fabricated endpoint.
    if(u>=25&&u<38&&v>=18&&v<30)depth=390; // Obstacle above the floor.
    const size_t offset=2*(v*64+u);img.data[offset]=depth&255;img.data[offset+1]=depth>>8;
  }
  for(int k=0;k<12;++k){
    img.header.stamp=node->now();nav_msgs::msg::Odometry pose;pose.header.frame_id="world";pose.header.stamp=img.header.stamp;
    pose.pose.pose.position.z=.6;pose.pose.pose.orientation.w=0.;pose.pose.pose.orientation.y=1.;
    posepub->publish(pose);imagepub->publish(img);spin(8);
  }
  EXPECT_GT(ground_count,200u)<<"remaining point z range="<<measured_min_z<<","<<measured_max_z;EXPECT_GT(obstacle_count,10u);
  EXPECT_EQ(map.getOccupancy(Eigen::Vector3d(0,0,.213)),1);
  // A sampled pixel away from the obstacle projects near this floor point.
  const double d=std::round(800./(1.-.08*(12.-32.)/60.))/1000.;
  const Eigen::Vector3d floor(-(12.-32.)/60.*d,(10.-24.)/60.*d,.6-d);
  EXPECT_EQ(map.getOccupancy(floor),0);EXPECT_FALSE(map.isUnknown(floor));
  EXPECT_TRUE(map.isUnknown(Eigen::Vector3d(1.5,1.5,1.1)));
  node.reset();rclcpp::shutdown();
}
