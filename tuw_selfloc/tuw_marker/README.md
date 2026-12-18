# tuw_marker

Library for known (landmark) markers, e.g. ArUco markers placed in the environment.

`tuw_marker::MarkersHdl` ([`markers_hdl.hpp`](include/tuw_marker/markers_hdl.hpp)) reads a `known_markers.yml`
file into a `marker_msgs/MarkerWithCovarianceArray` and finds markers by id. An example file is
[`tuw_selfloc_ekf2d/config/selfloc/known_markers.yml`](../tuw_selfloc_ekf2d/config/selfloc/known_markers.yml).

```cpp
#include "tuw_marker/markers_hdl.hpp"

tuw_marker::MarkersHdl markers;
markers.load("known_markers.yml");           // throws std::runtime_error on a bad file
const auto * m = markers.find(7);            // nullptr if there is no marker 7
```

Each marker is stored as a 2D pose: position (x, y, z) and a rotation about z by `yaw`, so the x-axis of the pose
is the direction the marker face is looking.

The covariance of each marker is the optional top-level `covariance` of the file (zero if missing). A marker can
override it with its own `covariance`. Both are either 6 values, the diagonal (variances of x, y, z [m²],
roll, pitch, yaw [rad²]), or 36 values, the full 6x6 matrix row-major:

```yaml
frame_id: "map"
covariance: [0.0001, 0.0001, 0.0, 0.0, 0.0, 0.0025]  # sigma x, y: 0.01 m, sigma yaw: 0.05 rad
markers:
  - {id: 0, x: 0.00, y: 0.95, z: 0.08, yaw: -1.57}
  - {id: 1, x: 1.45, y: 0.95, z: 0.08, yaw: -1.57, covariance: [0.0004, 0.0004, 0.0, 0.0, 0.0, 0.01]}
```

## Node `marker_server`

Composable node `tuw_marker::MarkerMapNode` (also executable `marker_server`). It loads a markers file and
publishes all markers as `marker_msgs/MarkerWithCovarianceArray` on `marker/map`, every `publish_period` seconds
(ROS timer on the node clock, so it follows `use_sim_time`). `header.frame_id` comes from the file, `header.stamp`
is the time of publishing.

```bash
ros2 launch tuw_marker marker_map.launch.py
ros2 launch tuw_marker marker_map.launch.py namespace:=p1a use_sim_time:=true
ros2 run tuw_marker marker_server --ros-args -p markers_file:=/path/to/markers.yml
```

| Parameter | Default | Description |
|---|---|---|
| `markers_file` | [`config/marker_map/default.yml`](config/marker_map/default.yml) of this package | markers file, read at startup |
| `publish_period` | `1.0` | [s] time between two messages, startup only |

The launch file has the arguments `namespace`, `markers_file`, `publish_period` and `use_sim_time`.

## Use in another package

```cmake
find_package(tuw_marker REQUIRED)
target_link_libraries(my_target PUBLIC tuw_marker::tuw_marker)
```

```xml
<depend>tuw_marker</depend>
```
