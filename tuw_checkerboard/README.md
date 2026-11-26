# tuw_checkerboard

Detects one checkerboard in a camera image and estimates its pose relative to the camera.
The detection uses the OpenCV checkerboard functions (`findChessboardCorners`, `cornerSubPix`), the pose is computed with `solvePnP`.

The defaults are for a board with 9×6 interior corners (10×7 squares) and 25 mm squares, see [pattern/checkerboard9x6.pdf](pattern/checkerboard9x6.pdf).
Print it at 100 % (no "fit to page") and check the square size with a ruler; set `checkerboard_square_size` to the measured size.
An 8×6 pattern is in [pattern/checkerboard8x6.pdf](pattern/checkerboard8x6.pdf); use it with `checkerboard_columns:=8` and its printed square size.

## Node

| Item | Value |
|------|-------|
| Executable | `checkerboard` |
| Node name | `checkerboard` |
| Component | `tuw_checkerboard::CheckerboardNode` |
| Source | [src/checkerboard_node.cpp](src/checkerboard_node.cpp) |

### Subscribed topics

Relative names, resolved in the node namespace.

| Topic | Type | Notes |
|-------|------|-------|
| `image` | `sensor_msgs/msg/Image` | any encoding `cv_bridge` can convert to `mono8`; via `image_transport` |
| `camera_info` | `sensor_msgs/msg/CameraInfo` | must contain a calibration (`K`), otherwise no pose is computed |

Both are subscribed with sensor data QoS (best effort), which connects to reliable and best-effort publishers.

### Published topics

| Topic | Type | Enabled by |
|-------|------|------------|
| `/tf` | `tf2_msgs/msg/TFMessage` | `publish_tf` (default `true`): `<image frame_id>` → `frame_id` |
| `markers` | `marker_msgs/msg/MarkerDetection` | `publish_marker` (default `true`) |
| `fiducials` | `marker_msgs/msg/FiducialDetection` | `publish_fiducials` (default `false`): object and image points of all corners, `K` and `D` |
| `pose` | `geometry_msgs/msg/PoseStamped` | `publish_pose` (default `false`) |

The pose is the pose of the checkerboard in the camera frame (the `frame_id` of the image). This is the camera *optical* frame convention: z forward, x right, y down.
The board origin is one of the outer interior corners, x points along the rows and y along the columns (z = x × y).
Which outer corner becomes the origin depends on the order in which OpenCV finds the corners.

### Parameters

Defined in [src/checkerboard_node_parameters.yaml](src/checkerboard_node_parameters.yaml) (`generate_parameter_library`).
All parameters except `frame_id` and `image_transport` can be changed at runtime (`ros2 param set`, `rqt_reconfigure`), the next image uses the new values.

| Parameter | Type | Default | Range | Meaning |
|-----------|------|---------|-------|---------|
| `frame_id` | string | `checkerboard` | read-only | child frame of the published tf |
| `image_transport` | string | `raw` | read-only | transport used to subscribe to `image` (e.g. `compressed`) |
| `show_camera_image` | bool | `true` | | show the image with the detection in an OpenCV window |
| `show_camera_image_waitkey` | int | `2` | 1 – 1000 | `cv::waitKey` time [ms] |
| `input_raw` | bool | `true` | | `true`: distorted image, uses `K` and `D`; `false`: rectified image, uses `P` and no distortion |
| `rotate_camera_image_180` | bool | `false` | | rotate the input image by 180° |
| `publish_tf` | bool | `true` | | publish tf |
| `publish_marker` | bool | `true` | | publish `markers` |
| `publish_fiducials` | bool | `false` | | publish `fiducials` |
| `publish_pose` | bool | `false` | | publish `pose` |
| `checkerboard_columns` | int | `9` | 3 – 20 | interior corners per row |
| `checkerboard_rows` | int | `6` | 3 – 20 | interior corners per column |
| `checkerboard_square_size` | double | `0.025` | 0.001 – 1.0 | square size [m] |
| `checkerboard_min_square_size` | int | `10` | 1 – 100 | minimal square size [px], used for `distance_max` in `markers` |
| `adaptive_thresh` | bool | `true` | | `CALIB_CB_ADAPTIVE_THRESH` |
| `normalize_image` | bool | `false` | | `CALIB_CB_NORMALIZE_IMAGE` |
| `filter_quads` | bool | `false` | | `CALIB_CB_FILTER_QUADS` |
| `fast_check` | bool | `false` | | `CALIB_CB_FAST_CHECK` |
| `subpixelfit` | bool | `true` | | refine the corners with `cornerSubPix` |
| `subpixelfit_window_size` | int | `8` | 1 – 20 | half of the side length of the `cornerSubPix` search window [px] |

## Run

With a camera in the namespace `camera` (`/camera/image`, `/camera/camera_info`):

```bash
ros2 run tuw_checkerboard checkerboard --ros-args -r __ns:=/camera \
  -p checkerboard_columns:=9 -p checkerboard_rows:=6 -p checkerboard_square_size:=0.025
```

If the camera publishes `image_raw` instead of `image`, add `-r image:=image_raw`.

### Demo launch file

[launch/demo.launch.py](launch/demo.launch.py) starts the checkerboard node and rviz2 ([config/demo.rviz](config/demo.rviz)).
It does not start a camera: start your camera driver first, so that it publishes `<namespace>/image` and `<namespace>/camera_info`, e.g. with `tuw_camera`:

```bash
ros2 launch tuw_camera demo.launch.py namespace:=camera   # or any other camera driver
ros2 launch tuw_checkerboard demo.launch.py
ros2 launch tuw_checkerboard demo.launch.py checkerboard_square_size:=0.03 rviz:=false
ros2 launch tuw_checkerboard demo.launch.py namespace:=my_camera
```

The rviz config shows `/camera/image` and `/camera/pose` and uses `camera_link` as fixed frame (the default `frame_id` of `tuw_camera`).
With another namespace or camera frame, change them in rviz.

### As a component

```bash
ros2 run rclcpp_components component_container --ros-args -r __node:=vision_container
ros2 component load /vision_container tuw_checkerboard tuw_checkerboard::CheckerboardNode -r __ns:=/camera
```

### Camera calibration files

[config/camera_info](config/camera_info) contains sample camera calibration files (`logitech.yaml`, `sample.yaml`, `trust.yaml`).
They can be used as `camera_info_url`, e.g. `camera_info_url:=file://$(ros2 pkg prefix tuw_checkerboard)/share/tuw_checkerboard/config/camera_info/logitech.yaml`.
The `camera_name` inside the file must match the camera name of the driver.
