cmake_minimum_required(VERSION 3.20)
project(the_8th_leg_planner)
set(CMAKE_CXX_STANDARD 20) # ball_interactive uses std::format
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(the_8th_leg_interfaces REQUIRED)

add_executable(rrt_planner src/rrt_planner.cpp)
target_include_directories(rrt_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(rrt_planner PUBLIC c_std_17 cxx_std_20)  # Require C17 and C++20
target_link_libraries(
rrt_planner
${rclcpp_TARGETS}
${moveit_core_TARGETS}
${moveit_ros_planning_TARGETS}
${visualization_msgs_TARGETS}
${moveit_ros_planning_interface_TARGETS}
)

add_executable(rrt_planner_star src/rrt_planner_star.cpp)
target_include_directories(rrt_planner_star PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(rrt_planner_star PUBLIC c_std_17 cxx_std_20)  # Require C17 and C++20
target_link_libraries(
rrt_planner_star
${rclcpp_TARGETS}
${moveit_core_TARGETS}
${moveit_ros_planning_TARGETS}
${visualization_msgs_TARGETS}
${moveit_ros_planning_interface_TARGETS}
)

add_executable(ball_interactive src/ball_interactive.cpp)
target_link_libraries(ball_interactive PUBLIC
  rclcpp::rclcpp
  interactive_markers::interactive_markers
  geometry_msgs::geometry_msgs 
  nav_msgs::nav_msgs
  tf2::tf2 
  tf2_ros::tf2_ros 
  tf2_geometry_msgs::tf2_geometry_msgs
  ros_gz_interfaces::ros_gz_interfaces 
)

add_executable(catch_executor src/catch_executor.cpp)
target_include_directories(catch_executor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(catch_executor PUBLIC c_std_17 cxx_std_20)
target_link_libraries(
catch_executor
${rclcpp_TARGETS}
${moveit_core_TARGETS}
${moveit_ros_planning_TARGETS}
${visualization_msgs_TARGETS}
${moveit_ros_planning_interface_TARGETS}
${sensor_msgs_TARGETS}
trajectory_msgs::trajectory_msgs
)

install(TARGETS rrt_planner rrt_planner_star DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/intercept_node.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/catch_monitor.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/catch_goal_node.py DESTINATION lib/${PROJECT_NAME})
install(TARGETS rrt_planner rrt_planner_star catch_executor DESTINATION lib/${PROJECT_NAME})
install(TARGETS ball_interactive DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
