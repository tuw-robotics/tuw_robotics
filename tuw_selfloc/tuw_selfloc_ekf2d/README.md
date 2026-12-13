# tuw_selfloc_ekf2d

2D self-localization of a differential-drive robot with an extended Kalman filter (EKF).

- **Prediction:** wheel odometry, read from the tf `odom -> base_link`.
- **Correction:** ArUco marker detections of markers whose poses in the map are known.

The node estimates the pose of `base_link` in `map`. It publishes this pose on a topic and as the tf `map -> odom`.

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
- Set the initial pose close to the robot's real start pose. The values above match the tmux defaults `x1`, `y1` and `yaw1`.
- The node is also a component (`tuw_selfloc_ekf2d::EKF2DNode`), so it can be loaded into a component container.

**Requirements while running:**
- A marker detector publishing `marker_msgs/MarkerDetection` on `marker`, e.g. `aruco_tracker` from `ros_aruco_opencv`.
- The tf `odom -> base_link`, e.g. from the `diff_drive_controller`.
- The tf from `base_link` to the camera frame, from the `robot_state_publisher`.

**Only one node may publish `map -> odom`.** Don't run `ekf2D` together with another source of this tf, such as `imr_pose_tools pose2tf`.

**Namespaced robots:** if the robot runs in a namespace and `/tf` is remapped to `tf`, start the node in the same namespace with the same remapping.

## Interfaces

### Subscribed topics

| topic | type | content |
|---|---|---|
| `marker` | `marker_msgs/MarkerDetection` | marker detections. Each message runs one filter step. |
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
| `known_markers` | `<share>/config/selfloc/known_markers.yml` | file with the known marker poses |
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

The default file is [config/selfloc/known_markers.yml](config/selfloc/known_markers.yml). It holds the markers of the `gz_pb_playground` setup.

```yaml
frame_id: "map"
marker_dict: "4X4_50"
size: 0.10              # side length of the black marker square [m]
sigma_position: 0.0     # optional, std. dev. of the marker position [m]
sigma_yaw: 0.05         # optional, std. dev. of the marker yaw [rad]

markers:
  - {id: 0, x: 0.00, y: 0.95, z: 0.08, yaw: -1.57}
  - ...
```

- `id`: the ArUco marker id.
- `x`, `y`, `z`: position of the marker centre in `frame_id` [m].
- `yaw`: the direction the printed face of the marker points to [rad]. A marker on the left wall that faces into the field has `yaw: 0.0`.

If the file can't be read, a field is missing or an id appears twice, the node stops with a fatal error.

To use your own file:

```bash
ros2 run tuw_selfloc_ekf2d ekf2D --ros-args -p known_markers:=/path/to/markers.yml
```

## More information

[ai_info.md](ai_info.md) describes the filter equations, the frame and marker conventions, the tests that were run and the open points.
