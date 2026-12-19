# tuw_gamepad: 
Package containing a node to publish motion commands based on input on a gamepad without joy msgs.

## run
```
# with Twist
ros2 run tuw_gamepad gamepad_node --ros-args -p use_stamped_velocity:=false -p debug:=true
# with TwistStamped
ros2 run tuw_gamepad gamepad_node --ros-args -p use_stamped_velocity:=true -p debug:=true
# in namespace p1a (publishes TwistStamped on /p1a/cmd_vel), max angular velocity pi/2 rad/s
ros2 run tuw_gamepad gamepad_node --ros-args -r __ns:=/p1a -p use_stamped_velocity:=true -p scale_angular:=1.5708
```

![Logitech F710 default configuration](res/gamepad_f710.jpg)

The figure shows the default configuration of this package for a Logitech F710 gamepad
(mode switch on "X", mode LED off):
* __LB__ (`button_deadman: 4`): deadman button, must be held to publish motion
* __RB__ (`button_fast: 5`): hold to move 2x faster
* __right stick, vertical__ (`lx: 4`): drive / linear velocity v
* __left stick, horizontal__ (`az: 0`): steering / angular velocity w

## Arguments
* __rate__: default 10.0, Publishing rate in [hz]
* __frame_id__: default base_link, Frame used in TwistStamped messages
* __device__: default /dev/input/js0, Joystick device
* __use_stamped_velocity__: default false, On true it uses **TwistStamped** messages, otherwise **Twist**!
* __debug__: default false, On true it prints changes on the joystick
* __flip_angular_when_reversing__: default false, On true it flips the angular velocity when reversing
* __button_deadman__: default 4, button id deadman, if not pressed, no motion is published
* __button_fast__: default 5, button id fast, if pressed, the robot moves 2x faster
* __lx__: default 4, axis linear x  (-1 means not used)
* __ax__: default -1, axis angular x (-1 means not used)
* __ly__: default -1, axis linear y  (-1 means not used)
* __ay__: default -1, axis angular y (-1 means not used)
* __lz__: default -1, axis linear z  (-1 means not used)
* __az__: default 0, axis angular z (-1 means not used)
* __scale_linear__: default 1.0, scale linear in [m/s], range 0.0 to 10.0
* __scale_angular__: default 1.0, scale rotation in [rad/s], range 0.0 to 10.0
* __invert_linear__: default true, On true it inverts the linear axes, the kernel joystick API reports stick forward as negative
* __invert_angular__: default true, On true it inverts the angular axes, the kernel joystick API reports stick right as negative
