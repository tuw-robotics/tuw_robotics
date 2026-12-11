cmake_minimum_required(VERSION 3.28)
project(tuw_selfloc)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(marker_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
# plot window of EKF2DPlot (MathGL with FLTK, apt: libmgl-dev)
find_package(MathGL2 REQUIRED)
find_package(FLTK REQUIRED)

add_library(ekf2d_node SHARED
  src/ekf2d_node.cpp
  src/ekf2d.cpp
  src/ekf2d_plot.cpp
  src/markers_hdl.cpp
)
target_include_directories(ekf2d_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(ekf2d_node PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ament_index_cpp::ament_index_cpp
  ${marker_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS}
  Eigen3::Eigen
  yaml-cpp::yaml-cpp
)
target_include_directories(ekf2d_node PRIVATE ${FLTK_INCLUDE_DIR})
target_link_libraries(ekf2d_node PRIVATE
  mgl-fltk
  mgl
  ${FLTK_LIBRARIES}
)

rclcpp_components_register_node(ekf2d_node PLUGIN "tuw_selfloc::EKF2DNode" EXECUTABLE ekf2D)

install(DIRECTORY include
  DESTINATION include
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
  ekf2d_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()
