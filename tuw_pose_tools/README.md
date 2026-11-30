# tuw_pose_tools
## transform_pose
Node (`tuw_pose_tools::TransformPoseNode`, node name `tf2pose`) to compute where a known frame (e.g. the `map`) is
relative to the robot (`source_frame`, e.g. `base_link`), out of an observation of a landmark (e.g. an aruco board or a wall)
whose pose in the map is known.

The subscribed `geometry_msgs::msg::PoseStamped` is interpreted as the pose of `input_frame` (the landmark, e.g. `board`)
in the frame of its header (`msg->header.frame_id`, e.g. `camera_link`), e.g. the board pose published by the aruco tracker.
Together with two transforms from tf the node computes the pose of `target_frame` in `source_frame`:

```
  source_frame (base_link)
       ^
       | T_msg_source      tf lookup
       |
  msg_frame (camera_link, from msg->header.frame_id)
       |
       | T_msg_input       subscribed pose
       v
  input_frame (board)
       ^
       | T_target_input    tf lookup
       |
  target_frame (map)
```
(`a --> b`: pose of `b` expressed in `a`)

On every pose message the node
1. checks and looks up `msg_frame -> source_frame` (e.g. `camera_link -> base_link`) and `target_frame -> input_frame`
   (e.g. `map -> board`) at the time stamp of the message (timeout 0.1 s),
2. computes `T_target_source = T_target_input * T_msg_input⁻¹ * T_msg_source` (pose of `source_frame` in `target_frame`),
3. publishes the inverse `T_source_target` (pose of `target_frame` in `source_frame`) on `output`
   with `frame_id` = `source_frame` and the time stamp of the subscribed message.

If one of the transforms is not available, the message is skipped and a warning is logged (throttled).
At startup the node logs which transform is computed and which tfs are required.

### required tfs
*  `source_frame -> <msg->header.frame_id>`, e.g. `base_link -> camera_link` (robot description / `robot_state_publisher`)
*  `target_frame -> input_frame`, e.g. `map -> board` (known landmark pose, e.g. a static transform)

The direction in the tf tree does not matter for the lookup, only that the frames are connected.

### parameters
The parameters are read once at startup.
*  `source_frame` origin of the published pose (`frame_id` of the output). default `base_link`
*  `input_frame` frame the subscribed pose describes (the observed landmark). default `board`
*  `target_frame` frame whose pose is published, relative to `source_frame`. default `map`
*  `debug` currently unused. default `false`

### Topics

#### subscriptions

*  `input` pose msg of type __geometry_msgs::msg::PoseStamped__, pose of `input_frame` relative to `msg->header.frame_id`.
*  `/tf`, `/tf_static` used by the __TransformListener__.

#### publisher

*  `output` pose msg of type __geometry_msgs::msg::PoseStamped__, pose of `target_frame` relative to `source_frame`.

### usage

```bash
ros2 run tuw_pose_tools transform_pose --ros-args \
  -r input:=wall \
  -r output:=pose_map \
  -p input_frame:=wall
```

#### example: aruco board `wall`
The aruco tracker publishes the pose of the board `wall` (in the camera frame) on `board/wall`.
With `input_frame:=wall` the tf `map -> wall` (known board pose) is used and the pose of `map` relative to `base_link`
is published on `map`:

```bash
ros2 run tuw_pose_tools transform_pose --ros-args \
  -r input:=board/wall \
  -r output:=map \
  -p input_frame:=wall
```

Do not remap `output` to an existing topic with a different type: if a map server is running, `/map` is already used
(`nav_msgs/msg/OccupancyGrid`) and subscribers like rviz crash on topics with two types.
In that case use another output name, e.g. `-r output:=pose_map`.
With a namespaced robot (`use_namespace:=true` in `imr_bringup`) add `-r __ns:=/<ns> -r /tf:=tf -r /tf_static:=tf_static`,
in simulation add `-p use_sim_time:=true`.

## noise
Node (`tuw_pose_tools::PoseNoise`, node name `pose_noise`) to simulate a noisy object detection, e.g. a camera detecting a ball.
It subscribes to a ground truth `geometry_msgs::msg::PoseStamped`, adds noise and publishes the noisy pose.
The position is expected relative to the sensor (x forward, z up) and the noise is applied in spherical coordinates
(distance `r`, azimuth `phi` around z, polar angle `theta` from z):

* distance: `r + N(0,1) * noise_radius + N(0,1) * sigma_radius * r²` --> objects farther away are more noisy
* angles: `phi + N(0,1) * noise_angle + N(0,1) * sigma_angle / r²` (same for `theta`) --> objects closer are more noisy

A pose is dropped (not published) if
* a random draw is below `skip_rate` (simulates missed detections),
* the noisy distance is outside `[min_r, max_r]`,
* the noisy pose is outside the field of view (`fov_theta` vertical, `fov_phi` horizontal, both centred on the x-axis).

If `frame_id` is set, the subscribed pose is first transformed with tf into this frame (e.g. a ground truth pose in `world`
into the sensor frame `base_link`), the noise is added there and the output is in `frame_id`.
If the frame does not exist or the transform is not available, the pose is dropped and a warning is logged (throttled).
Otherwise header and orientation of the pose are passed through unchanged.

### parameters
All parameters except `frame_id`, `publish_pose` and `publish_point` can be changed at runtime (e.g. with `ros2 param set` or `rqt_reconfigure`).
*  `frame_id` target frame, the subscribed pose is transformed into it before the noise is added, startup only (empty = frame of the subscribed pose). default `""`
*  `skip_rate` probability that a pose is not published (0.0 = always published, 1.0 = never published). default `0.1`
*  `noise_radius` constant noise sigma on the distance [m]. default `0.0005`
*  `noise_angle` constant noise sigma on the angles [rad]. default `0.0001`
*  `sigma_radius` distance noise sigma, scaled with `r²` [m]. default `0.02`
*  `sigma_angle` angle noise sigma, scaled with `1/r²` [rad]. default `0.002`
*  `fov_phi` horizontal (azimuthal) field of view [rad]. default `1.2`
*  `fov_theta` vertical (polar) field of view [rad]. default `1.0`
*  `min_r` minimum detection range [m]. default `0.1`
*  `max_r` maximum detection range [m]. default `2.0`
*  `publish_pose` publish the noisy pose on `pose`, startup only (the topic is only created if `true`). default `true`
*  `publish_point` publish the noisy position on `point`, startup only (the topic is only created if `true`). default `false`

### Topics

#### subscriptions

*  `input` pose msg of type __geometry_msgs::msg::PoseStamped__, ground truth position relative to the sensor (or in any frame if `frame_id` is set).
*  `/tf`, `/tf_static` used by the __TransformListener__ (only if `frame_id` is set).

#### publisher

*  `pose` noisy pose msg of type __geometry_msgs::msg::PoseStamped__ (if `publish_pose` is `true`).
*  `point` noisy position msg of type __geometry_msgs::msg::PointStamped__ (if `publish_point` is `true`).

### usage

```bash
ros2 run tuw_pose_tools noise --ros-args -r __ns:=/r0 -r input:=<ground_truth_pose_topic> -r pose:=<detection_topic>
```

#### example: noisy ball detection
Adds noise to the ground truth pose of `ball01` (bridged from gazebo in frame `world`, see `imr_bringup/config/ros_gz_bridge/player.yaml`)
and publishes the detection on `/ball01/pose`.
With `frame_id:=base_link` the pose is transformed into the robot frame first, so the noise model, range and field of view
are relative to the robot (requires the tf `world -> ... -> base_link`).

```bash
ros2 run tuw_pose_tools noise --ros-args \
  -r input:=/ball01/ground_truth/pose \
  -r pose:=/ball01/pose \
  -p use_sim_time:=true \
  -p frame_id:=base_link
```

Without `frame_id` the noise is relative to the `world` origin and most balls are outside the default field of view and range,
open them up to keep all poses:

```bash
ros2 run tuw_pose_tools noise --ros-args \
  -r input:=/ball01/ground_truth/pose \
  -r pose:=/ball01/pose \
  -p use_sim_time:=true \
  -p fov_theta:=3.14 -p fov_phi:=3.14 -p max_r:=10.0 -p skip_rate:=0.0
```

With a namespaced robot (`use_namespace:=true`) the bridged topic is `/<ns>/ball01/ground_truth/pose`, add `-r __ns:=/<ns>`
and use the relative topics `ball01/ground_truth/pose` and `ball01/pose` together with `-r /tf:=tf -r /tf_static:=tf_static`.
