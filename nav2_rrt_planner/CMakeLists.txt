cmake_minimum_required(VERSION 3.8)
project(nav2_rrt_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

# Add your include directory
include_directories(
  include
)

# Add the plugin library
add_library(nav2_rrt_planner SHARED
  src/rrt_planner.cpp
)

# Link dependencies
ament_target_dependencies(nav2_rrt_planner
  nav2_core
  nav2_costmap_2d
  nav_msgs
  geometry_msgs
  pluginlib
  rclcpp
  tf2_ros
  visualization_msgs
)

# Install headers and plugin.xml
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS nav2_rrt_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  FILES plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

# Export plugin to pluginlib
pluginlib_export_plugin_description_file(nav2_core plugin.xml)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
