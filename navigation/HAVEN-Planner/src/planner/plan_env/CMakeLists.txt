cmake_minimum_required(VERSION 3.8)
project(plan_env)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(plan_env src/grid_map.cpp src/raycast.cpp src/local_ground.cpp)
target_include_directories(plan_env PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
ament_target_dependencies(plan_env
  cv_bridge geometry_msgs message_filters nav_msgs pcl_conversions rclcpp
  sensor_msgs tf2 tf2_ros visualization_msgs
)
target_link_libraries(plan_env Eigen3::Eigen ${PCL_LIBRARIES} ${OpenCV_LIBS})

install(TARGETS plan_env EXPORT export_plan_env
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_plan_env HAS_LIBRARY_TARGET)
ament_export_dependencies(
  cv_bridge Eigen3 geometry_msgs message_filters nav_msgs pcl_conversions
  rclcpp sensor_msgs tf2 tf2_ros visualization_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ceiling_surface test/test_ceiling_surface.cpp)
  target_link_libraries(test_ceiling_surface plan_env)
  ament_target_dependencies(test_ceiling_surface rclcpp sensor_msgs nav_msgs)
  ament_add_gtest(test_observed_free test/test_observed_free.cpp)
  target_link_libraries(test_observed_free plan_env)
  ament_target_dependencies(test_observed_free rclcpp sensor_msgs)
  ament_add_gtest(test_local_ground test/test_local_ground.cpp)
  target_include_directories(test_local_ground PRIVATE include)
  target_link_libraries(test_local_ground plan_env)
  ament_add_gtest(test_ground_raycaster test/test_ground_raycaster.cpp)
  target_link_libraries(test_ground_raycaster plan_env)
  ament_add_gtest(test_ground_raycast test/test_ground_raycast.cpp)
  target_link_libraries(test_ground_raycast plan_env)
  ament_target_dependencies(test_ground_raycast rclcpp sensor_msgs nav_msgs)
endif()

ament_package()
