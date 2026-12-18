# tuw_selfloc_ekf2d: background information on the ekf2D work

How the package was built and why, which conventions it relies on, how it was tested, and what is still open.
Written 2026-12-02, together with Claude.

## Purpose

`ekf2D` localizes a diffdrive robot in 2D with an extended Kalman filter.

- **Prediction:** wheel odometry, read from tf `odom -> base_link`.
- **Correction:** detections of ArUco markers whose poses in the map are known.

**Output:**
- `geometry_msgs/PoseWithCovarianceStamped` on `pose`, in frame `map` (covariance of x, y and yaw from the filter, z/roll/pitch are 0)
- tf `map -> odom`

## Data flow

```
camera/image_raw ──> aruco_tracker (ws00/src/ros_aruco_opencv) ──> marker (remapped to marker/detection)
                                                                        │
tf odom -> base_link (diff_drive_controller) ──────────────────────────┤
tf base_link -> sensor frame (robot_state_publisher) ──────────────────┤
playground-180x300.yml ──> marker_server ──> marker/map ───────────────┤
                                                                        v
                                                    ekf2D ──> pose (PoseWithCovarianceStamped, map)
                                                          ──> tf map -> odom
```

### The `marker` publisher in aruco_tracker

The tracker had no `marker` topic. It was added in `ws00/src/ros_aruco_opencv/aruco_opencv/src/aruco_tracker.cpp`, with `marker_msgs` added as a dependency in its CMakeLists.txt and package.xml.

Each processed image produces one `MarkerDetection` message, even when no markers are seen. The fields are filled like this:

| field | value |
|---|---|
| `header` | same as `aruco_detections`; poses are already transformed into `output_frame` if that parameter is set |
| `markers[]` | one entry per marker: `ids = [id]`, `ids_confidence = [1.0]`, `pose` |
| `type` | the dictionary name, e.g. `4X4_50` |
| `fov_horizontal`, `fov_vertical` | computed from the camera info (0 until the first camera info arrives) |
| `view_direction` | identity rotation |
| `distance_min`, `distance_max`, `distance_max_id` | 0 (not known to the tracker) |

### Tracker configuration

The config is `ws01/src/imr-robots/imr_bringup/config/aruco_tracker/4x4_50.yml`.

- **Compressed images:** `image_sub_compressed` had to be `False`. The Gazebo bridge only publishes raw `sensor_msgs/Image`, so with `True` the tracker received nothing.
- **Marker size:** `marker_size: 0.10` matches the `visual_marker` model's default `size:=0.1`. The marker texture is black edge to edge, and the white border is extra on top.
- **Output frame:** in the running simulation the tracker published in `base_link`.

## Files

| file | content |
|---|---|
| `include/tuw_selfloc_ekf2d/ekf2d.hpp`, `src/ekf2d.cpp` | `EKF2D`: the filter maths, no ROS (Eigen only) |
| `include/tuw_selfloc_ekf2d/ekf2d_node.hpp`, `src/ekf2d_node.cpp` | `EKF2DNode` (component, executable `ekf2D`): parameters, tf, topics |
| package `marker_server` ([tuw_marker](https://github.com/tuw-robotics/tuw_marker) repository, separate) | `marker_server` publishes a markers file on `marker/map`; `ekf2D` subscribes to it, no link dependency |
| `config/marker_server/playground-180x300.yml` | the 8 landmark markers of the real playground (same as `marker_server/config/marker_server/`), used by the demo |
| `config/selfloc/ekf2d.yml` | all `ekf2D` parameters with their defaults, used by the demo |

**Dependencies:** rclcpp, rclcpp_components, marker_msgs, tf2, tf2_ros, tf2_geometry_msgs, geometry_msgs, eigen. The demo launch file needs `marker_server` at runtime.

**License:** BSD-3-Clause.

## Conventions

These must stay consistent with each other.

### Known markers (`playground-180x300.yml`, `MarkersHdl`)

- **Source:** the poses come from the spawn commands of `m00`–`m07` in `ws01/src/imr-robots/tmux/gz_pb_playground.yml`. The marker id is the number in the texture file name, `4x4_50-<id>.png`.
- **Frame:** `frame_id: "map"`. The coordinates are Gazebo world coordinates, and in the simulation `map` coincides with `world`.
- **Yaw:** `yaw` is the direction the printed side of the marker faces. In the `visual_marker` model the image is on the plate's +z face. Spawn `pitch:=1.57` turns that face to +x, and spawn `yaw` then rotates it. So the face normal is `(cos(yaw), sin(yaw))`, and all markers face into the field.
- **Orientation in the message:** `MarkersHdl` stores each marker as a rotation about z by `yaw` only. The x-axis of the stored pose is the face normal.
- **Covariance:** from the `covariance` key of the markers file (default for all markers, a marker can override it; 6 diagonal or 36 row-major values, zero if missing). `playground-180x300.yml` sets 0.01 m for x, y and 0.05 rad for yaw by default; marker 1 overrides it as an example. The simulation file `imr_bringup/config/selfloc/known_markers.yml` sets only the yaw (0.05 rad, the spawn noise `sigma_angle:=0.05` of `spawn.launch.py`). The filter uses the x, y, yaw rows and columns (indices 0, 1, 5) as the 3x3 landmark covariance.
- **Load errors:** an unreadable file, missing fields or a duplicate id throw `std::runtime_error`. The node then stops with a fatal log message.

### Detected markers (from aruco_tracker)

- **Marker frame:** OpenCV ArUco convention, where z points out of the printed face.
- **Measured orientation:** the node takes the detected z-axis, transforms it into `base_link`, and uses `atan2(n.y, n.x)` as the face direction. This matches the known-marker yaw above.
- **Empty detections:** messages without markers may carry a different `header.frame_id` (the tracker only sets `output_frame` when there are markers). The sensor tf is therefore only looked up when markers are present.

### Frames in the simulation

| frame | published by |
|---|---|
| `odom -> base_link` | diff_drive_controller, from `imr_bringup/config/controllers/diffdrive_with_gripper.yaml` |
| `base_link -> camera -> camera_link` | robot_state_publisher; `camera_link` is the optical frame, and image headers use `camera_link` |
| `world` | Gazebo; `ground_truth/pose` is in frame `world` |

## Filter

### State

μ = [x, y, θ] is the pose of `base_link` in `map`.

### Prediction (odometry motion model)

The control input u = [ux, uy, uθ] is the odometry increment between two filter steps, expressed in the robot frame of the previous step:

```
u = to2D( T_odom_base(t_prev)^-1 * T_odom_base(t_now) )
```

Motion model:

```
x' = x + cosθ·ux − sinθ·uy
y' = y + sinθ·ux + cosθ·uy
θ' = θ + uθ

G = [[1, 0, −sinθ·ux − cosθ·uy],
     [0, 1,  cosθ·ux − sinθ·uy],
     [0, 0,  1]]

V = rotation(θ) for x and y, and 1 for θ
```

Noise model, with d = |(ux, uy)| and r = |uθ|:

```
σ_trans = α3·d + α4·r
σ_rot   = α1·r + α2·d
M       = diag(σ_trans², σ_trans², σ_rot²)
Σ'      = G Σ Gᵀ + V M Vᵀ
```

### Correction (one known marker)

The marker is at (mx, my) with yaw myaw. With dx = mx − x and dy = my − y:

```
range       r = √(dx² + dy²)
bearing     b = atan2(dy, dx) − θ
orientation o = myaw − θ          (only used if use_orientation is true)
```

Jacobian with respect to the robot state:

```
H  = [[−dx/r, −dy/r,  0],
      [ dy/q, −dx/q, −1],
      [ 0,     0,    −1]]         with q = r²
```

The landmark uncertainty Σm is propagated with the Jacobian with respect to the marker, Hm.

Measurement noise:

```
Q = diag((sigma_range + sigma_range_rel·r_meas)², sigma_bearing², sigma_orientation²)
R = Q + Hm Σm Hmᵀ
S = H Σ Hᵀ + R
```

Steps:
1. **Gate:** compute d² = νᵀ S⁻¹ ν. If `mahalanobis_gate > 0` and d² is larger, the measurement is rejected. The default 11.34 is the 99% chi-square value for 3 degrees of freedom.
2. **Update:** compute K = Σ Hᵀ S⁻¹ and apply the update.
3. **Covariance:** update Σ with the Joseph form, then symmetrize it. Angles are normalized to [−π, π).

### Recovery from overconfidence

This was added after the tests showed the filter could get stuck (see "Blind test" below).

- **Trigger:** frames where known markers are visible but every one is rejected by the gate are counted. Once `recovery_frames` such frames occur in a row, Σ is increased by `diag(initial_sigma_xy², initial_sigma_xy², initial_sigma_yaw²)` and a warning is logged.
- **Reset:** the counter goes back to 0 whenever a marker is applied.

### Timing and tf

- **What drives the filter:** each `marker` message runs one step: prediction to the message stamp, then a correction for every known marker in it. The tracker publishes every frame, including empty ones, so the filter steps at the camera rate (5 Hz in the simulation).
- **Odometry lookup:** tf `odom -> base_link` is looked up at the image stamp, with a 0.1 s timeout. The node relies on the tf listener's own thread, so the blocking lookup is fine.
- **map -> odom:** computed as `T_map_base · T_odom_base⁻¹` at the image stamp. A 20 Hz wall timer sends it stamped `now + transform_tolerance` (0.1 s), the same future-dating amcl uses.
- **Time jumps:** if time goes backwards (simulation reset), the odometry reference is restarted.
- **Thread safety:** a mutex guards the filter state and the noise parameters, so the node is safe in a multi-threaded component container.

## Parameters

| parameter | default | changeable while running | meaning |
|---|---|---|---|
| `map_frame` / `odom_frame` / `base_frame` | `map` / `odom` / `base_link` | no | frames |
| `tf_rate` | 20.0 | no | Hz of the `map -> odom` tf (0 = no tf) |
| `transform_tolerance` | 0.1 | no | future-dating of the tf [s] |
| `initial_x` / `initial_y` / `initial_yaw` | 0 / 0 / 0 | no | initial pose |
| `initial_sigma_xy` / `initial_sigma_yaw` | 0.5 / 0.5 | no | initial std. dev.; also the minimum on `initialpose` and the step size of the recovery |
| `alpha1` | 0.1 | yes | rotation noise from rotation [rad/rad] |
| `alpha2` | 0.05 | yes | rotation noise from translation [rad/m] |
| `alpha3` | 0.05 | yes | translation noise from translation [m/m] |
| `alpha4` | 0.01 | yes | translation noise from rotation [m/rad] |
| `sigma_range` | 0.02 | yes | constant range std. dev. [m] |
| `sigma_range_rel` | 0.05 | yes | range std. dev. growing with distance [m/m] |
| `sigma_bearing` | 0.03 | yes | bearing std. dev. [rad], must be > 0 |
| `sigma_orientation` | 0.2 | yes | marker orientation std. dev. [rad], must be > 0 |
| `mahalanobis_gate` | 11.34 | yes | gate on d² (0 = off) |
| `use_orientation` | true | yes | also use the measured marker orientation |
| `recovery_frames` | 10 | yes | frames in a row with all markers rejected before the uncertainty is widened (0 = off) |

**How runtime changes work:**
- `on_set` validates the new value: no negative values, and the two angle sigmas must be > 0. The descriptors also carry ranges.
- `post_set` copies the values into the filter structs.

**Gotcha:** `ros2 param set /ekf2D mahalanobis_gate 1e-9` fails, because YAML reads `1e-9` as a string. Write `0.000000001` instead.

**Other topics:** `initialpose` (`geometry_msgs/PoseWithCovarianceStamped`, frame must be `map`) resets the filter. The covariance diagonal is raised to at least the initial sigmas.

## Tests that were run

### Offline simulation (no ROS)

A standalone program drove a robot in the 16-marker arena using the same noise model as the filter. It was run once and not kept.

- **Jacobians:** the analytic Jacobians matched numerical derivatives (max difference ~3e-10).
- **Convergence:** started 0.29 m and 0.19 rad off, the filter reached an rms position error of 2.5 cm.
- **Consistency:** the mean NEES was 3.3, close to the ideal 3 for 3 degrees of freedom.
- **Outliers:** injected orientation flips were rejected by the gate.

### Gazebo simulation, compared with `ground_truth/pose`

**Setup:**
- **Session:** the `imr` tmux session from `gz_pb_single_player.yml` was running, with aruco_tracker publishing `marker`.
- **Node:** `ekf2D` was started with `use_sim_time:=true`.
- **Recording:** a script drove the robot via `/cmd_vel` (`TwistStamped`) and recorded `/pose`, `/ground_truth/pose` and `/diff_drive_controller/odom`. Poses were matched by timestamp within 0.05 s.
- **Odometry baseline:** the odometry was aligned to ground truth once at the start and then left to drift.

**Driving test:** 6 s standing, then 2 turns in place at 0.6 rad/s, then one circle (v = 0.1, ω = 0.5, r = 0.2 m), then 4 s standing.

| phase | EKF position rms | EKF yaw rms | odometry alone, yaw rms |
|---|---|---|---|
| standing | 1.5 cm | 0.010 rad | — |
| rotate in place | 0.7 cm | 0.019 rad | 0.95 rad |
| circle | 0.9 cm | 0.009 rad | 1.76 rad |
| standing after | 1.0 cm | 0.001 rad | 1.86 rad |

- **Convergence from a wrong start:** starting 0.2 m, 0.2 m and 0.3 rad off ground truth, the filter converged in about 1.5 s.
- **Runtime parameter changes:** setting `sigma_bearing` while running worked. A negative `alpha1` was rejected.

**Blind test:**
1. `mahalanobis_gate` was set to 0.000000001, so every marker was rejected.
2. The robot turned once on odometry only.
3. The gate was set back to 11.34.

| | after the blind turn | 1 s after markers are back |
|---|---|---|
| before the recovery step | 0.83 rad | 0.83 rad; stays there, all markers rejected |
| with the recovery step | 0.83 rad | 0.015 rad |

Before the recovery step, a second blind turn built on the error and ended 1.66 rad off. Raising `alpha1` to 0.3 did not prevent this either: odometry error that is systematic rather than random is not covered by a white-noise model.

## Findings outside this package

- **The simulated odometry is poor in rotation.** It loses about 13% of every rotation (0.83 rad per full turn).
  - **Part of the cause:** `ws01/src/imr-robots/imr_bringup/config/controllers/diffdrive_with_gripper.yaml` has `wheel_separation: 0.13`, but the model's wheels (`left_wheel_link` and `right_wheel_link`) are at y = ±0.068, which is 0.136 m apart. This mismatch accounts for about 4.6%, or 0.29 rad per turn.
  - **The rest:** probably wheel slip when turning in place.
  - **Status:** not changed, because the file is in the `imr-robots` repo.
- **Only one `map -> odom` publisher may run.** The student section of `gz_pb_single_player.yml` (between `REMOVE_START` and `REMOVE_END`) runs `imr_pose_tools pose2tf` from ground truth, which also publishes `map -> odom`. It must not run together with `ekf2D`.

## Running it

```
ros2 run tuw_selfloc_ekf2d ekf2D --ros-args -p use_sim_time:=true -p initial_x:=-1.0 -p initial_y:=1.0 -p initial_yaw:=-0.9
```

The initial values above match the tmux defaults `x1`, `y1` and `yaw1`. A natural place for this command is the `tf_map->odom` pane in the tmux file, which is still empty.

**Namespaced robots:** `player.launch.py` with `use_namespace:=true` remaps `/tf` to the relative `tf`. In that case the node needs the same remapping and must run in the namespace.

## Open points and ideas

- Fix `wheel_separation` in the controller config. With better odometry, the α values could be tuned down.
- The aruco_tracker estimates each marker's pose from one image. Small markers can flip between two poses; the gate catches this. Setting `use_orientation:=false` uses only range and bearing.
- There are no unit tests in the package yet. The offline simulation would be a good start for a gtest.
- Two log messages at startup can be ignored:
  - an "extrapolation into the past" warning in the first second, while the tf buffer is still filling
  - `qos_overrides` parameters from the tf broadcaster, which the node no longer echoes
