cmake_minimum_required(VERSION 3.28)
project(tuw_pose_tools)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(tuw_map2odom_node SHARED
  src/map2odom_node.cpp
)
target_include_directories(tuw_map2odom_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(tuw_map2odom_node PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${geometry_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
)

rclcpp_components_register_node(tuw_map2odom_node PLUGIN "tuw_pose_tools::Map2OdomNode" EXECUTABLE map2odom)

add_library(tuw_noise_node SHARED
  src/noise_node.cpp
)
target_include_directories(tuw_noise_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(tuw_noise_node PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${geometry_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
)

rclcpp_components_register_node(tuw_noise_node PLUGIN "tuw_pose_tools::PoseNoise" EXECUTABLE noise)

add_library(tuw_transform_pose_node SHARED
  src/transform_pose_node.cpp
)
target_include_directories(tuw_transform_pose_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(tuw_transform_pose_node PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${geometry_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
)

rclcpp_components_register_node(tuw_transform_pose_node PLUGIN "tuw_pose_tools::TransformPoseNode" EXECUTABLE transform_pose)

install(DIRECTORY include
  DESTINATION include
)

install(TARGETS
  tuw_map2odom_node
  tuw_noise_node
  tuw_transform_pose_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()