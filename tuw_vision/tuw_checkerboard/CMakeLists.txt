cmake_minimum_required(VERSION 3.28)
project(tuw_checkerboard)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(marker_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(image_geometry REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d highgui)
find_package(generate_parameter_library REQUIRED)

# ROS parameters, generated from the yaml file
generate_parameter_library(checkerboard_node_parameters
  src/checkerboard_node_parameters.yaml)

add_library(checkerboard_node SHARED
  src/checkerboard_node.cpp)
target_include_directories(checkerboard_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(checkerboard_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_link_libraries(checkerboard_node PUBLIC
  checkerboard_node_parameters
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${marker_msgs_TARGETS}
  image_transport::image_transport
  image_geometry::image_geometry
  cv_bridge::cv_bridge
  tf2::tf2
  tf2_ros::tf2_ros
  ${OpenCV_LIBS})

# Generates and installs the "checkerboard" executable (lib/${PROJECT_NAME}/checkerboard),
# the node can also be loaded into a component container
rclcpp_components_register_node(checkerboard_node
  PLUGIN "tuw_checkerboard::CheckerboardNode"
  EXECUTABLE checkerboard)

install(DIRECTORY include/
  DESTINATION include)

ament_export_targets(export_tuw_checkerboard)
install(
  TARGETS
  checkerboard_node
  checkerboard_node_parameters
  EXPORT export_tuw_checkerboard
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(
  DIRECTORY launch config pattern
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_uncrustify)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_uncrustify REQUIRED)
  ament_uncrustify(MAX_LINE_LENGTH 200)
endif()

ament_package()
