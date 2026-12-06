cmake_minimum_required(VERSION 3.5)
project(onboard_detector)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(PCL REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)


include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/dynamicDetector.cpp
  src/uvDetector.cpp
  src/dbscan.cpp
  src/kalmanFilter.cpp
)

add_executable(detector_node src/detector_node.cpp)

target_link_libraries(${PROJECT_NAME} ${PCL_LIBRARIES} ${OpenCV_LIBS})
target_link_libraries(detector_node ${PROJECT_NAME} rclcpp::rclcpp)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  sensor_msgs
  diagnostic_msgs
  cv_bridge
  OpenCV
  image_transport
  vision_msgs
  PCL
  visualization_msgs
  nav_msgs
  message_filters
  tf2_ros
  tf2
  tf2_geometry_msgs
  pcl_conversions
)

install(TARGETS
  detector_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY
  launch
  cfg
  DESTINATION share/${PROJECT_NAME}/
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION include/${PROJECT_NAME}
)

include(CTest)
if(BUILD_TESTING)
  add_executable(person_association_test test/person_association_test.cpp)
  add_test(NAME person_association_unit COMMAND person_association_test)
  add_executable(track_id_pool_test test/track_id_pool_test.cpp)
  target_compile_options(track_id_pool_test PRIVATE -UNDEBUG)
  add_test(NAME track_id_pool_unit COMMAND track_id_pool_test)
  add_executable(pose_time_buffer_test test/pose_time_buffer_test.cpp)
  target_compile_options(pose_time_buffer_test PRIVATE -UNDEBUG)
  add_test(NAME pose_time_buffer_unit COMMAND pose_time_buffer_test)
  add_executable(ground_surface_test test/ground_surface_test.cpp)
  add_test(NAME ground_surface_unit COMMAND ground_surface_test)
  add_executable(core_motion_test test/core_motion_test.cpp)
  add_test(NAME core_motion_unit COMMAND core_motion_test)
  add_executable(dynamic_state_test test/dynamic_state_test.cpp)
  add_test(NAME dynamic_state_unit COMMAND dynamic_state_test)
  add_executable(semantic_foreground_test test/semantic_foreground_test.cpp src/dbscan.cpp)
  add_test(NAME semantic_foreground_unit COMMAND semantic_foreground_test)
endif()
ament_package()
