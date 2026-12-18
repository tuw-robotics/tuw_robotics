# tuw_robotics
ROS2 package collection from TU Wien robotics lab. 

## packages
- [tuw](./tuw_utils/tuw/README.md): Classes and functions which are making life easier in ROS2
- [tuw_camera](./tuw_vision/tuw_camera/README.md): libcamera based camera driver for USB (UVC) webcams and Raspberry Pi camera modules, with format conversion (e.g. YUYV → mono8), camera_info / calibration support and image_transport republishing.
- [tuw_checkerboard](./tuw_vision/tuw_checkerboard/README.md): Detects a checkerboard with OpenCV and publishes its pose relative to the camera as tf, marker_msgs and geometry_msgs/PoseStamped.
- [tuw_gamepad](./tuw_teleop/tuw_gamepad/README.md): This package is a simple gamepad/joy node. it works perfectly with an F710 Wireless Gamepad built by Logitech.
- [tuw_mouse](./tuw_teleop/tuw_mouse/README.md): Teleoperation with the mouse, publishes geometry_msgs/TwistStamped; linear_x and angular_z are set with two sliders in an OpenCV window.
- [tuw_json](./tuw_utils/tuw_json/README.md): This package allows to read and write tuw_msgs into json files
- [tuw_rviz_shapes](./tuw_rviz/tuw_rviz_shapes): RViz2 plugins for tuw_msgs 
- [tuw_rviz_marker](./tuw_rviz/tuw_rviz_marker/README.md): RViz2 plugins to visualize marker_msgs (MarkerDetection, MarkerWithCovariance, MarkerWithCovarianceArray).
- [tuw_rosbag](./tuw_utils/tuw_rosbag/README.md): Record, play and compress rosbags (lossless with zstd or png, lossy with jpeg); the bags are stored in the rosbag folder of the source package.
- [tuw_marker](./tuw_selfloc/tuw_marker/README.md): Library for known (landmark) markers: reads a known_markers.yml file into a marker_msgs/MarkerWithCovarianceArray (used by tuw_selfloc_ekf2d).

## developer and AI notes
See [Developer and AI Notes](./Notes.md) for code formatting and how to release the packages with bloom.

## branches on github.com
- __ros2__: this is the stable working branch 
- __ros2-devel__: this is the devel branch and may be unstable
- __humble__: indexed in [rosdistro/humble/distribution.yaml](https://github.com/ros/rosdistro/blob/master/humble/distribution.yaml)
- __jazzy__: indexed in [rosdistro/jazzy/distribution.yaml](https://github.com/ros/rosdistro/blob/master/jazzy/distribution.yaml)
- __rolling__: indexed in [rosdistro/rolling/distribution.yaml](https://github.com/ros/rosdistro/blob/master/rolling/distribution.yaml)
