# tuw_selfloc_ekf2d

2D self-localization of a differential-drive robot with an extended Kalman filter (EKF).

- **Prediction:** wheel odometry, read from the tf `odom -> base_link`.
- **Correction:** ArUco marker detections of markers whose poses in the map are known.

The node estimates the pose of `base_link` in `map`. It publishes this pose on a topic and as the tf `map -> odom`.

## Demo with a recorded bag

```bash
ros2 launch tuw_selfloc_ekf2d demo.launch.py
ros2 launch tuw_selfloc_ekf2d demo.launch.py rate:=0.5
```

![ekf2D demo in rviz](res/sreenshot_ekf2d_playground00.png)
![ekf2D demo in rviz](res/sreenshot_ekf2d_playground01.png)

The demo in rviz: the known markers `#0` to `#7` of the playground, the robot at its estimated pose
(`Robot on Map (Selfloc)`), the marker detections and the camera image of the bag.

[`launch/demo.launch.py`](launch/demo.launch.py) plays the bag `config/rosbag/p1a_2026-12-11_16-12-37_jpeg90`
(the real robot p1a, 100 s), includes `ekf_and_map.launch.py` (`ekf2D` with the parameters of `config/selfloc/ekf2d.yml`, `marker_server` with
`config/marker_server/playground-180x300.yml`) and starts rviz with `config/rviz/default.rviz`.

- Everything runs in the namespace `p1a`, with `/tf` and `/tf_static` remapped to the relative `p1a/tf` and
  `p1a/tf_static`, as in the bag.
- All nodes use the bag time (`use_sim_time`). The bag has no `/clock`, so the player publishes it (`--clock`).
- The bag already holds the marker detections. They were recorded on `p1a/marker`; the player remaps them to
  `p1a/marker/detection`. No aruco tracker is needed. The camera image
  is jpeg compressed (`p1a/camera/image_raw/compressed`); the rviz camera display uses the `compressed`
  transport.
- The player starts after `delay` (2 s), so `ekf2D` and rviz don't miss `tf_static` and the first markers.

| Argument | Default | Description |
|---|---|---|
| `namespace` | `p1a` | namespace of `ekf2D`, rviz and the bag topics (other values remap the bag topics) |
| `bag` | the bag in `config/rosbag/` | bag to play |
| `rate` | `1.0` | playback speed |
| `delay` | `2.0` | [s] wait before the bag is played |
| `params_file` | `config/selfloc/ekf2d.yml` | parameter file of `ekf2D` |
| `markers_file` | `config/marker_server/playground-180x300.yml` | markers file published by `marker_server` on `marker/map` |
| `rviz` | `true` | start rviz |
| `rviz_config` | `config/rviz/default.rviz` | rviz config file |
| `initial_x`, `initial_y`, `initial_yaw` | empty | initial pose of the filter; overrides `params_file` if set |

## Build

```bash
colcon build --packages-select tuw_selfloc_ekf2d
source install/setup.bash
```

## Run

```bash
ros2 run tuw_selfloc_ekf2d ekf2D --ros-args \
  -p use_sim_time:=true \
  -p initial_x:=-1.0 -p initial_y:=1.0 -p initial_yaw:=-0.9
```

- Set `use_sim_time:=true` when running with Gazebo.
- All parameters with their defaults are in [`config/selfloc/ekf2d.yml`](config/selfloc/ekf2d.yml); load a copy with
  `--params-file <file>`.
- Set the initial pose close to the robot's real start pose. The values above match the tmux defaults `x1`, `y1` and `yaw1`.
- The node is also a component (`tuw_selfloc_ekf2d::EKF2DNode`), so it can be loaded into a component container.

**Requirements while running:**
- The known markers as `marker_msgs/MarkerWithCovarianceArray` on `marker/map`, e.g. from the
  `marker_server` package (`ros2 run marker_server marker_server --ros-args -p markers_file:=<file>`). Until the first map
  arrives, the filter only follows the odometry.
- A marker detector publishing `marker_msgs/MarkerDetection` on `marker/detection`, e.g. `aruco_tracker` from
  `ros_aruco_opencv`. The tracker publishes on `marker`, so remap: `-r marker/detection:=marker`.
- The tf `odom -> base_link`, e.g. from the `diff_drive_controller`.
- The tf from `base_link` to the camera frame, from the `robot_state_publisher`.

**Only one node may publish `map -> odom`.** Don't run `ekf2D` together with another source of this tf, such as `imr_pose_tools pose2tf`.

**Namespaced robots:** if the robot runs in a namespace and `/tf` is remapped to `tf`, start the node in the same namespace with the same remapping.

## Launch ekf2D with its marker map

```bash
ros2 launch tuw_selfloc_ekf2d ekf_and_map.launch.py namespace:=p1a detection_topic:=marker
```

[`launch/ekf_and_map.launch.py`](launch/ekf_and_map.launch.py) starts `ekf2D` and `marker_server`,
which publishes `markers_file` on `marker/map`. `/tf` and `/tf_static` are remapped to the relative `tf` and `tf_static`.

| Argument | Default | Description |
|---|---|---|
| `namespace` | empty | namespace of both nodes |
| `use_sim_time` | `false` | use `/clock` (simulation or bag playback) |
| `markers_file` | `config/marker_server/playground-180x300.yml` | markers file published by `marker_server` on `marker/map` |
| `params_file` | `config/selfloc/ekf2d.yml` | parameter file of `ekf2D` |
| `detection_topic` | `marker/detection` | detections read by `ekf2D`; `marker` for `aruco_tracker` |
| `initial_x`, `initial_y`, `initial_yaw` | empty | initial pose of the filter; overrides `params_file` if set |

## Interfaces

### Subscribed topics

| topic | type | content |
|---|---|---|
| `marker/detection` | `marker_msgs/MarkerDetection` | marker detections. Each message runs one filter step. |
| `marker/map` | `marker_msgs/MarkerWithCovarianceArray` | known (landmark) markers in `map`, poses and covariances. Every message replaces the known markers. |
| `initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | resets the filter to this pose. The frame must be `map`. Works with the "2D Pose Estimate" tool in RViz. |

### Published topics

| topic | type | content |
|---|---|---|
| `pose` | `geometry_msgs/PoseWithCovarianceStamped` | estimated pose in `map`. The covariance holds x, y and yaw. |

### tf

| | |
|---|---|
| needed | `odom -> base_link`, `base_link -> <camera frame>` |
| published | `map -> odom`, at `tf_rate` |

## Parameters

### Set at startup only

| parameter | default | meaning |
|---|---|---|
| `map_frame` | `map` | frame of the estimated pose and the known markers |
| `odom_frame` | `odom` | odometry frame |
| `base_frame` | `base_link` | robot frame |
| `tf_rate` | 20.0 | rate of the `map -> odom` tf [Hz]; 0 = no tf |
| `transform_tolerance` | 0.1 | how far the tf stamp is set into the future [s] |
| `initial_x`, `initial_y`, `initial_yaw` | 0.0 | initial pose [m, m, rad] |
| `initial_sigma_xy`, `initial_sigma_yaw` | 0.5 | initial std. dev. [m, rad] |

### Changeable while running

| parameter | default | meaning |
|---|---|---|
| `alpha1` | 0.1 | motion noise: rotation from rotation [rad/rad] |
| `alpha2` | 0.05 | motion noise: rotation from translation [rad/m] |
| `alpha3` | 0.05 | motion noise: translation from translation [m/m] |
| `alpha4` | 0.01 | motion noise: translation from rotation [m/rad] |
| `sigma_range` | 0.02 | constant range std. dev. [m] |
| `sigma_range_rel` | 0.05 | range std. dev. per meter of distance [m/m] |
| `sigma_bearing` | 0.03 | bearing std. dev. [rad], must be > 0 |
| `sigma_orientation` | 0.5 | marker orientation std. dev. [rad], must be > 0 |
| `mahalanobis_gate` | 11.34 | rejects measurements whose squared Mahalanobis distance is above this value; 0 = off, 11.34 = 99 % for 3 dof |
| `use_orientation` | true | also use the measured marker orientation, not only range and bearing |
| `recovery_frames` | 10 | after this many frames in a row where known markers are seen but all are rejected, the uncertainty is widened by the initial sigmas; 0 = off |

Example:

```bash
ros2 param set /ekf2D sigma_bearing 0.05
```

Write small numbers without exponent notation, e.g. `0.000000001`, not `1e-9`. Otherwise the value is read as a string and the call fails.

## Known markers file

The node reads the known markers from `marker/map`. The `marker_server` package publishes them from a markers
file, see [tuw_marker](https://github.com/tuw-robotics/tuw_marker). [config/marker_server/playground-180x300.yml](config/marker_server/playground-180x300.yml)
holds the markers of the real 1.80 m x 3.00 m playground (same file as in `marker_server`) and is used by the demo launch file.

```yaml
frame_id: "map"

markers:
  - {id: 0, x: 0.00, y: 0.95, z: 0.08, yaw: -1.57}
  - ...
```

- `id`: the ArUco marker id.
- `x`, `y`, `z`: position of the marker centre in `frame_id` [m].
- `yaw`: the direction the printed face of the marker points to [rad]. A marker on the left wall that faces into the field has `yaw: 0.0`.

If the file can't be read, a field is missing or an id appears twice, `marker_server` stops with an error.

```bash
ros2 run marker_server marker_server --ros-args -p markers_file:=/path/to/markers.yml
```

## More information

[ai_info.md](ai_info.md) describes the filter equations, the frame and marker conventions, the tests that were run and the open points.
