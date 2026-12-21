# tuw_robotics
ROS2 package collection from TU Wien robotics lab. 

## packages
- [tf2_geometry](./tuw_utils/tf2_geometry/README.md): 2D geometry on top of tf2: Point2D, Line2D, LineSegment2D, Transform2D, conversions from 3D tf2 types.
- [tuw](./tuw_utils/tuw/README.md): Classes and functions which are making life easier in ROS2
- [tuw_camera](./tuw_vision/tuw_camera/README.md): libcamera based camera driver for USB (UVC) webcams and Raspberry Pi camera modules, with format conversion (e.g. YUYV → mono8), camera_info / calibration support and image_transport republishing.
- [tuw_checkerboard](./tuw_vision/tuw_checkerboard/README.md): Detects a checkerboard with OpenCV and publishes its pose relative to the camera as tf, marker_msgs and geometry_msgs/PoseStamped.
- [tuw_gamepad](./tuw_teleop/tuw_gamepad/README.md): This package is a simple gamepad/joy node. it works perfectly with an F710 Wireless Gamepad built by Logitech.
- [tuw_mouse](./tuw_teleop/tuw_mouse/README.md): Teleoperation with the mouse, publishes geometry_msgs/TwistStamped.
- [tuw_json](./tuw_utils/tuw_json/README.md): This package allows to read and write tuw_msgs into json files
- The RViz2 plugins for tuw_msgs (formerly `tuw_rviz_shapes`) moved to the package `tuw_rviz` in the repository `tuw_common`.
- [tuw_rosbag](./tuw_utils/tuw_rosbag/README.md): Record, play and compress rosbags (lossless with zstd or png, lossy with jpeg); the bags are stored in the rosbag folder of the source package.

## developer and AI notes
See [Developer and AI Notes](./DEVELOPMENT.md) for code formatting and how to release the packages with bloom.

## branches on github.com
- __rolling-devel__: development branch (default branch), merged into `lyrical` and `rolling`
- __humble__: indexed in [rosdistro/humble/distribution.yaml](https://github.com/ros/rosdistro/blob/master/humble/distribution.yaml)
- __jazzy__: indexed in [rosdistro/jazzy/distribution.yaml](https://github.com/ros/rosdistro/blob/master/jazzy/distribution.yaml)
- __lyrical__: indexed in [rosdistro/lyrical/distribution.yaml](https://github.com/ros/rosdistro/blob/master/lyrical/distribution.yaml)
- __rolling__: indexed in [rosdistro/rolling/distribution.yaml](https://github.com/ros/rosdistro/blob/master/rolling/distribution.yaml)
