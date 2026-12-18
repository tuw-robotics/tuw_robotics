# tuw_mouse

Teleoperation with the mouse. The node `teleop` opens a small window with a coordinate cross for the
linear velocity `v` and the angular velocity `w`. Clicking into the window publishes the selected velocities
as `geometry_msgs/msg/TwistStamped` (or `geometry_msgs/msg/Twist`) on `cmd_vel`.

## run

```bash
ros2 run tuw_mouse teleop
ros2 run tuw_mouse teleop --ros-args -p max_v:=0.5 -p max_w:=2.0 -p rate:=20.0 -r cmd_vel:=/r0/cmd_vel
ros2 run tuw_mouse teleop --ros-args -p max_v:=1.0 -p rate:=20.0 -p window_size:=300 -r __ns:=/p1a
```

The node is also a component (`tuw_mouse::MouseTeleopNode`) and can be loaded into a component container.

## the window

<img src="res/screenshot_mouse_telop_nothing_published.png" alt="teleop window, nothing published" width="300"/>

* `v` points upwards and `w` to the left, zero is in the center.
* The axes span from `-max` to `+max`. The outer markings are 10% of the window size away from the border and
  stand for `max_v` and `max_w`, the inner markings for the half max values.
* Top left: the values `[v, w]` at the current mouse position.
* Bottom right, in green: `published: [v, w]`, the values of the last click, `nan` as long as nothing was clicked.
* All values are limited to `max_v` / `max_w` and rounded to `res_v` / `res_w`.
* Closing the window ends the program.

## mouse buttons

| button             | action |
|--------------------|--------|
| left, pressed      | publishes as long as the button is pressed, the velocities follow the mouse (red X) |
| right click        | publishes the clicked velocities continuously until the `timeout` (orange X with a circle) |
| right click again  | stops the continuous publishing |
| middle click       | stops the continuous publishing, or, if stopped, publishes the last velocities again for the `timeout` period |

Nothing is published if no button is active.

### left button: publishing while pressed

<img src="res/screenshot_mouse_telop_publishing.png" alt="publishing with the left mouse button" width="300"/>

The red X marks the published velocities, here `v = 0.60 m/s` and `w = -0.35 rad/s` (turning right).
The node publishes with `rate` only while the left button is pressed and stops as soon as it is released.

### right button: publishing continuously with a timeout

<img src="res/screenshot_mouse_telop_publishing_with_timeout.png" alt="publishing continuously after a right click" width="300"/>

After a right click the X is orange with a circle and the velocities, here `v = 0.65 m/s` and `w = 0.65 rad/s`,
are published continuously without holding a button. The publishing stops after `timeout` seconds, with a
second right click or with a middle click. A middle click restarts the last velocities for another `timeout` period.

## namespace

<img src="res/screenshot_mouse_telop_namespaced.png" alt="teleop window with a namespace" width="300"/>

The window title is `teleop`, with the namespace first if one is used:

```bash
ros2 run tuw_mouse teleop --ros-args -r __ns:=/p1a   # window title /p1a/teleop, publishes on /p1a/cmd_vel
```

## parameters

| parameter              | default     | description |
|------------------------|-------------|-------------|
| `frame_id`             | `base_link` | frame_id of the published `TwistStamped` |
| `use_stamped_velocity` | `true`      | on true it uses **TwistStamped** messages, otherwise **Twist** |
| `max_v`                | `1.0`       | max linear velocity [m/s] |
| `max_w`                | `1.0`       | max angular velocity [rad/s] |
| `res_v`                | `0.05`      | resolution of the linear velocity [m/s], the values are rounded to it (0 = no rounding) |
| `res_w`                | `0.05`      | resolution of the angular velocity [rad/s], the values are rounded to it (0 = no rounding) |
| `timeout`              | `2.0`       | continuous publishing after a right or middle click stops after this time [s], <= 0 means no timeout |
| `rate`                 | `10.0`      | publish rate and window update rate [Hz] |
| `window_size`          | `300`       | width and height of the window [pixel] |
