cmake_minimum_required(VERSION 3.28)
project(tuw_selfloc_viz)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
# plot window (MathGL with FLTK, apt: libmgl-dev)
find_package(MathGL2 REQUIRED)
find_package(FLTK REQUIRED)

add_library(viz_node SHARED
  src/viz_node.cpp
)
target_include_directories(viz_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(viz_node PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${geometry_msgs_TARGETS}
)
target_include_directories(viz_node PRIVATE ${FLTK_INCLUDE_DIR})
target_link_libraries(viz_node PRIVATE
  mgl-fltk
  mgl
  ${FLTK_LIBRARIES}
)

rclcpp_components_register_node(viz_node PLUGIN "tuw_selfloc_viz::VizNode" EXECUTABLE viz)

install(DIRECTORY include
  DESTINATION include
)

install(TARGETS
  viz_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()
