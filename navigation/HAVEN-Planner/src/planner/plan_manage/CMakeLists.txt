cmake_minimum_required(VERSION 3.8)
project(haven_planner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(bspline_opt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(path_searching REQUIRED)
find_package(plan_env REQUIRED)
find_package(rclcpp REQUIRED)
find_package(haven_planner_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(traj_utils REQUIRED)
find_package(visualization_msgs REQUIRED)

set(haven_planner_dependencies
  ament_index_cpp bspline_opt geometry_msgs nav_msgs path_searching plan_env
  rclcpp haven_planner_msgs sensor_msgs std_msgs tf2 tf2_geometry_msgs tf2_ros
  traj_utils visualization_msgs)

add_executable(haven_planner_node
  src/haven_planner_node.cpp
  src/scan_replan_fsm.cpp
  src/planner_manager.cpp)
target_include_directories(haven_planner_node PRIVATE include)
ament_target_dependencies(haven_planner_node ${haven_planner_dependencies})
target_link_libraries(haven_planner_node Eigen3::Eigen)

foreach(target open_loop_controller closed_loop_controller go2_kinematic_sim go2_gait_publisher slash_kinematic_sim slash_gait_publisher)
  add_executable(${target} src/${target}.cpp)
  target_include_directories(${target} PRIVATE include)
  ament_target_dependencies(${target}
    bspline_opt geometry_msgs nav_msgs rclcpp haven_planner_msgs sensor_msgs
    std_msgs tf2 tf2_geometry_msgs tf2_ros)
  target_link_libraries(${target} Eigen3::Eigen)
endforeach()

install(TARGETS
  haven_planner_node open_loop_controller closed_loop_controller
  go2_kinematic_sim go2_gait_publisher slash_kinematic_sim slash_gait_publisher
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME} OPTIONAL)
install(FILES launch/default.rviz launch/slash.rviz DESTINATION share/${PROJECT_NAME}/rviz OPTIONAL)
install(PROGRAMS scripts/keypoint_recorder.py scripts/slash_leg_controller.py scripts/leg_height_control.py scripts/ground_plane_publisher.py scripts/leg_height_gui.py
  scripts/slash_leg_height_feedback.py scripts/navigation_command_gate.py scripts/navigation_prior_bridge.py scripts/leg_height_to_posture.py scripts/goal_frame_bridge.py scripts/height_experiment_goal.py
  DESTINATION lib/${PROJECT_NAME} OPTIONAL)

if(BUILD_TESTING)
  add_executable(test_spatial_tracker test/test_spatial_tracker.cpp)
  target_include_directories(test_spatial_tracker PRIVATE include)
  target_link_libraries(test_spatial_tracker Eigen3::Eigen)
  target_compile_options(test_spatial_tracker PRIVATE -UNDEBUG)
  add_test(NAME test_spatial_tracker COMMAND test_spatial_tracker)
  add_executable(test_wheel_timing test/test_wheel_timing.cpp)
  target_include_directories(test_wheel_timing PRIVATE include)
  ament_target_dependencies(test_wheel_timing bspline_opt)
  target_link_libraries(test_wheel_timing Eigen3::Eigen)
  # This standalone numerical test uses assertions even in Release builds.
  target_compile_options(test_wheel_timing PRIVATE -UNDEBUG)
  add_test(NAME test_wheel_timing COMMAND test_wheel_timing)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_slash_height_floor test/test_slash_height_floor.py TIMEOUT 15)
  ament_add_pytest_test(test_dynamic_controller test/test_dynamic_controller.py TIMEOUT 45 ENV ROS_DOMAIN_ID=188)
  ament_add_pytest_test(test_joint_controller test/test_joint_controller.py TIMEOUT 30 ENV ROS_DOMAIN_ID=189)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_static_prior_grid test/test_static_prior_grid.cpp)
  ament_target_dependencies(test_static_prior_grid plan_env path_searching rclcpp sensor_msgs)
  target_link_libraries(test_static_prior_grid Eigen3::Eigen)
  set_tests_properties(test_static_prior_grid PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=186")
  ament_add_gtest(test_dynamic_local_path test/test_dynamic_local_path.cpp)
  target_include_directories(test_dynamic_local_path PRIVATE include)
  ament_target_dependencies(test_dynamic_local_path bspline_opt)
  target_link_libraries(test_dynamic_local_path Eigen3::Eigen)
  ament_add_gtest(test_active_escape test/test_active_escape.cpp)
  ament_add_gtest(test_joint_rollout test/test_joint_rollout.cpp)
  target_include_directories(test_joint_rollout PRIVATE include)
  target_link_libraries(test_joint_rollout Eigen3::Eigen)
  target_include_directories(test_active_escape PRIVATE include)
  target_link_libraries(test_active_escape Eigen3::Eigen)
  ament_add_gtest(test_intent_frs test/test_intent_frs.cpp)
  target_include_directories(test_intent_frs PRIVATE include)
  target_link_libraries(test_intent_frs Eigen3::Eigen)
  ament_add_gtest(test_height_safety test/test_height_safety.cpp test/test_height_cloud.cpp)
  target_include_directories(test_height_safety PRIVATE include)
  target_link_libraries(test_height_safety Eigen3::Eigen)
  ament_target_dependencies(test_height_safety sensor_msgs)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_planner_startup.py TIMEOUT 30)
  add_launch_test(test/test_waypoint_parameters.py TIMEOUT 30)
endif()

ament_package()
