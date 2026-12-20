if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_geometry 
    test_vector2.cpp 
    test_vector4.cpp 
    test_point2d.cpp 
    test_line2d.cpp
    test_plane3d.cpp
    test_transform2d.cpp
    test_linesegment2d.cpp
    test_convert.cpp)  # Need to link .cpp file under test

  target_include_directories(test_geometry PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../include>
    $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(test_geometry tf2_geometry)


  install(
    TARGETS test_geometry
    DESTINATION lib/${PROJECT_NAME}
  )
endif()
