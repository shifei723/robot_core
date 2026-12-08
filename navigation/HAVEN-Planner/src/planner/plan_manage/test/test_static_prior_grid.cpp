#include <gtest/gtest.h>
#include <plan_env/grid_map.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <thread>

TEST(StaticPriorGrid, CannotBeClearedByLiveEvidenceAndReplacesAtomically) {
  rclcpp::init(0,nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    {"grid_map.static_prior_enabled",true},{"grid_map.resolution",.05},
    {"grid_map.sliding_map_size_x",4.},{"grid_map.sliding_map_size_y",4.},{"grid_map.sliding_map_size_z",2.},
    {"grid_map.obstacles_inflation_z_up",.3},{"grid_map.obstacles_inflation_z_down",.4},
    {"grid_map.double_cylinder_radius",.43},{"grid_map.world_bound_enable",false},
    {"grid_map.p_hit",.85},{"grid_map.p_miss",.3},{"grid_map.p_min",.12},{"grid_map.p_max",.98},{"grid_map.p_occ",.8},
    {"grid_map.skip_pixel",2},{"grid_map.depth_filter_margin",0}
  });
  auto node=std::make_shared<rclcpp::Node>("static_prior_grid_test",options);
  GridMap map;map.initMap(node.get());
  auto pub=node->create_publisher<sensor_msgs::msg::PointCloud2>("/dynamic_obstacles/static_prior",rclcpp::QoS(1).transient_local());
  auto send=[&](double x,const std::string& frame="world") {
    sensor_msgs::msg::PointCloud2 msg;msg.header.frame_id=frame;msg.header.stamp=node->now();
    sensor_msgs::PointCloud2Modifier mod(msg);mod.setPointCloud2FieldsByString(1,"xyz");mod.resize(1);
    sensor_msgs::PointCloud2Iterator<float> ix(msg,"x"),iy(msg,"y"),iz(msg,"z");*ix=x;*iy=0;*iz=.21;
    pub->publish(msg);
    for(int i=0;i<25;++i) {rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  };
  send(1.01);
  const Eigen::Vector3d original(1.01,0,.21);
  EXPECT_EQ(map.getOccupancy(original),1);
  map.setOccupancy(original,0);
  EXPECT_EQ(map.getOccupancy(original),1);
  EXPECT_EQ(map.getInflateOccupancy(Eigen::Vector3d(.81,0,.28),0),1);
  map.resetBuffer();
  EXPECT_EQ(map.getOccupancy(original),1);
  EXPECT_LT(map.queryCeilingHeight(Eigen::Vector3d(1.01,0,.28),0),.22);
  send(.51,"wrong_frame");
  EXPECT_EQ(map.getOccupancy(original),1);
  send(.51);
  EXPECT_EQ(map.getOccupancy(original),0);
  EXPECT_EQ(map.getOccupancy(Eigen::Vector3d(.51,0,.21)),1);
  node.reset();rclcpp::shutdown();
}

#include <path_searching/dyn_a_star.h>

TEST(StaticPriorGrid, AnchoredHeightLatticeRetainsNarrowLowPassage) {
  rclcpp::init(0,nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    {"grid_map.static_prior_enabled",true},{"grid_map.resolution",.05},
    {"grid_map.sliding_map_size_x",4.},{"grid_map.sliding_map_size_y",4.},{"grid_map.sliding_map_size_z",1.2},
    {"grid_map.double_cylinder_radius",.05},{"grid_map.double_cylinder_offset",0.},
    {"grid_map.world_bound_enable",false},{"grid_map.height_min",.1622},{"grid_map.height_max",.4},
    {"grid_map.body_top_offset",.328},{"grid_map.ceiling_margin",.05},
    {"grid_map.allow_unverified_ceiling_clearance",true},
    {"grid_map.p_hit",.85},{"grid_map.p_miss",.3},{"grid_map.p_min",.12},{"grid_map.p_max",.98},{"grid_map.p_occ",.8},
    {"grid_map.skip_pixel",2},{"grid_map.depth_filter_margin",0}
  });
  auto node=std::make_shared<rclcpp::Node>("height_lattice_grid_test",options);
  auto map=std::make_shared<GridMap>();map->initMap(node.get());
  auto pub=node->create_publisher<sensor_msgs::msg::PointCloud2>("/dynamic_obstacles/static_prior",rclcpp::QoS(1).transient_local());
  std::vector<Eigen::Vector3f> points;
  for(int x=-8;x<=8;++x)for(int y=-39;y<=39;++y)points.emplace_back(x*.05f,y*.05f,.575f);
  sensor_msgs::msg::PointCloud2 msg;msg.header.frame_id="world";msg.header.stamp=node->now();
  sensor_msgs::PointCloud2Modifier mod(msg);mod.setPointCloud2FieldsByString(1,"xyz");mod.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> ix(msg,"x"),iy(msg,"y"),iz(msg,"z");
  for(const auto& p:points){*ix=p.x();*iy=p.y();*iz=p.z();++ix;++iy;++iz;}
  pub->publish(msg);
  for(int i=0;i<25;++i){rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  // Unsupported volumetric occupancy retains the original full-cell bound,
  // including the cell that also contains a more precise prior surface.
  for(const auto& p:points)map->setOccupancy(p.cast<double>(),1);
  EXPECT_NEAR(map->queryCeilingHeight({0,0,.28},0),.55,1e-6);
  AStar search;search.initGridMap(map,{60,60,16});
  // Midpoint-origin layers are .2822,.2322,.1822,.1322: none lie in
  // [.1622,.1720], although that entire interval is physically feasible.
  EXPECT_NE(search.AstarSearch(.05,{- .8,0,.2822},{.8,0,.2822},.2),ASTAR_RET::SUCCESS);
  search.height_lattice_anchor=.1622;
  ASSERT_EQ(search.AstarSearch(.05,{-.8,0,.2822},{.8,0,.2822},.5),ASTAR_RET::SUCCESS);
  auto path=search.getPath();ASSERT_FALSE(path.empty());double minimum=1.;
  for(const auto& p:path){minimum=std::min(minimum,p.z());EXPECT_GE(p.z(),.1622-1e-9);EXPECT_EQ(map->getInflateOccupancyAdaptive(p,0),0);}
  EXPECT_NEAR(minimum,.1622,1e-6);
  node.reset();rclcpp::shutdown();
}

TEST(StaticPriorGrid, PlanarSearchCannotCutBetweenOccupiedCornerNeighbours) {
  rclcpp::init(0,nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    {"grid_map.resolution",.05},{"grid_map.sliding_map_size_x",2.},
    {"grid_map.sliding_map_size_y",2.},{"grid_map.sliding_map_size_z",1.},
    {"grid_map.double_cylinder_radius",0.},{"grid_map.double_cylinder_offset",0.},
    {"grid_map.obstacles_inflation_z_up",0.},{"grid_map.obstacles_inflation_z_down",0.},
    {"grid_map.world_bound_enable",false},{"grid_map.height_min",.249},{"grid_map.height_max",.251},
    {"grid_map.allow_unverified_ceiling_clearance",true},
    {"grid_map.p_hit",.85},{"grid_map.p_miss",.3},{"grid_map.p_min",.12},
    {"grid_map.p_max",.98},{"grid_map.p_occ",.8},{"grid_map.skip_pixel",2},{"grid_map.depth_filter_margin",0}
  });
  auto node=std::make_shared<rclcpp::Node>("planar_edge_grid_test",options);
  auto map=std::make_shared<GridMap>();map->initMap(node.get());
  map->setOccupancy({.075,.025,.25},1);
  map->setOccupancy({.025,.075,.25},1);
  AStar search;search.initGridMap(map,{40,40,8});
  const Eigen::Vector3d start(.025,.025,.25),goal(.125,.125,.25);
  ASSERT_EQ(search.AstarSearch(.05,start,goal,.5),ASTAR_RET::SUCCESS);
  const auto path=search.getPath();ASSERT_GE(path.size(),3u);
  double length=0.;
  for(size_t i=1;i<path.size();++i) {
    const Eigen::Vector3d d=path[i]-path[i-1];length+=d.head<2>().norm();
    for(int k=0;k<=10;++k)EXPECT_EQ(map->getInflateOccupancyAdaptive(path[i-1]+d*(k/10.),0),0);
  }
  EXPECT_GT(length,(goal-start).norm()+.02)<<"Do not accept a zero-width diagonal gap";
  node.reset();rclcpp::shutdown();
}

TEST(StaticPriorGrid, ExecutionFootprintDoesNotInheritSearchTrackingMargin) {
  rclcpp::init(0,nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    {"grid_map.resolution",.05},{"grid_map.sliding_map_size_x",3.},
    {"grid_map.sliding_map_size_y",3.},{"grid_map.sliding_map_size_z",2.},
    {"grid_map.double_cylinder_radius",.459},{"grid_map.double_cylinder_offset",0.},
    {"grid_map.obstacles_inflation_z_up",.1},{"grid_map.obstacles_inflation_z_down",.4},
    {"grid_map.world_bound_enable",false},{"grid_map.height_min",.249},{"grid_map.height_max",.251},
    {"grid_map.p_hit",.85},{"grid_map.p_miss",.3},{"grid_map.p_min",.12},
    {"grid_map.p_max",.98},{"grid_map.p_occ",.8},{"grid_map.skip_pixel",2},{"grid_map.depth_filter_margin",0}
  });
  auto node=std::make_shared<rclcpp::Node>("execution_margin_grid_test",options);
  GridMap map;map.initMap(node.get());
  const Eigen::Vector3d pose(.025,.025,.25);
  map.setOccupancy({.425,.025,.25},1);
  EXPECT_EQ(map.getInflateOccupancy(pose,0),1);
  EXPECT_EQ(map.getExecutionInflateOccupancy(pose,0,.334,0.),0);
  map.setOccupancy({.325,.025,.25},1);
  EXPECT_EQ(map.getExecutionInflateOccupancy(pose,0,.334,0.),1);
  EXPECT_EQ(map.getExecutionInflateOccupancy(pose,0,.25,.18),1);
  EXPECT_EQ(map.getExecutionInflateOccupancy(pose,1.57079632679,.25,.18),0);
  map.resetBuffer();
  // A single high lidar hit must still block the unknown wall beneath it.
  map.setOccupancy({.125,.025,.625},1);
  EXPECT_EQ(map.getExecutionInflateOccupancy(pose,0,.334,0.),1);
  node.reset();rclcpp::shutdown();
}
