# tuw_mouse_teleop

Teleoperation with the mouse: publishes motion commands as `geometry_msgs/msg/TwistStamped`.

At the moment `mouse_teleop_node` opens a window with two sliders for `linear_x` and `angular_z` (0.0 ... 1.0) and publishes the twist with a fixed rate.

```bash
ros2 run tuw_mouse_teleop mouse_teleop_node
ros2 run tuw_mouse_teleop mouse_teleop_node --ros-args -p linear_x:=0.2 -p angular_z:=0.5 -p rate:=20.0 -r cmd_vel:=/r0/cmd_vel
```

| parameter   | default     | description                     |
|-------------|-------------|---------------------------------|
| `frame_id`  | `base_link` | frame_id of the published twist |
| `linear_x`  | `0.1`       | initial linear velocity [m/s], changed with the slider (0.0 ... 1.0) |
| `angular_z` | `0.0`       | initial angular velocity [rad/s], changed with the slider (0.0 ... 1.0) |
| `rate`      | `10.0`      | publish rate [Hz]               |
| `window_size` | `300`     | width and height of the window [pixel] |
