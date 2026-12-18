cmake_minimum_required(VERSION 3.28)

project(tuw_rosbag)

find_package(ament_cmake REQUIRED)

# the bags stay in the source folder rosbag/, only the launch files are installed
install(
  DIRECTORY
    launch
  DESTINATION share/${PROJECT_NAME}
)

# lossless zstd compression of bags: ros2 run tuw_rosbag compress_bag.py <bag>
install(
  PROGRAMS
    scripts/compress_bag.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
