# tuw_camera: developer notes

How the code works inside, for anyone changing it. How to use the nodes
(launch files, parameters, formats, calibration) is in [README.md](README.md).

## Source layout

| File | Content |
|---|---|
| [`src/capture/capture_node.cpp`](src/capture/capture_node.cpp) | `CaptureNode`: picks and configures the camera, allocates buffers, wires everything together |
| [`src/capture/request_handler.cpp`](src/capture/request_handler.cpp) | `RequestHandler`: an `rclcpp::Waitable` that moves completed libcamera requests onto the ROS executor, publishes them and queues them again |
| [`src/capture/stream_handler.cpp`](src/capture/stream_handler.cpp) | `StreamHandlerImpl<...>`: one class per conversion type. Converts a buffer into a ROS message and publishes it |
| [`src/capture/convert.cpp`](src/capture/convert.cpp) | `FORMAT_MAP`: which libcamera pixel format can be published as which ROS encoding, and how |
| [`src/capture/buffer_context.cpp`](src/capture/buffer_context.cpp) | `BufferContext`: `mmap` of one libcamera frame buffer (read only) |
| [`src/capture/camera_controls_handler.cpp`](src/capture/camera_controls_handler.cpp) | `CameraControlsHandler`: libcamera controls as `controls.*` ROS parameters |
| [`src/capture/capture_node_parameters.yaml`](src/capture/capture_node_parameters.yaml) | static parameters, generated with `generate_parameter_library` (`tuw_camera::Params`, `ParamListener`) |
| [`src/transport/transport_node.cpp`](src/transport/transport_node.cpp) | `TransportNode`: republishes `image` through all `image_transport` plugins except `raw` |
| [`include/tuw_camera/`](include/tuw_camera) | headers of the classes above |

Both nodes are built as component libraries (`tuw_camera_capture_node`,
`tuw_camera_transport_node`). `rclcpp_components_register_node` also builds
the standalone executables `camera_capture` and `camera_transport` from them.

## CaptureNode startup

Everything happens in the constructor, in this order. Any failure throws, so
the node doesn't start half configured.

1. **Parameters:** `ParamListener` reads the static parameters. All of them are `read_only`.
2. **Camera manager:** `init_camera_manager()` returns the one `libcamera::CameraManager` of the process. libcamera allows only one per process, so several `CaptureNode`s in one container share it through a `weak_ptr`.
3. **`acquire_camera()`:** takes the camera with the id from `camera`, or the first one listed if `camera` is empty. It logs all ids.
4. **`log_supported_formats()`:** logs for each stream role every pixel format and resolution, and the `target_format`s that `FORMAT_MAP` offers for it.
5. **`configure_camera()`:** `generateConfiguration(roles)`, then overrides `width`, `height` and `format` where set, then `validate()`:
   - `Invalid` throws.
   - `Adjusted` only warns, so the camera may run with a different size or format than requested. Check the `Configured stream:` log line.
6. **`allocate_buffers()`:** a `FrameBufferAllocator` for each stream. The number of requests is the **smallest** buffer count over all streams.
7. **`RequestHandler`:** creates the requests and the `CameraControlsHandler`, applies the initial controls to every request, and measures the time offset (see [Timestamps](#timestamps)).
8. **`create_stream_handlers()`:** one `StreamHandler` per stream, chosen with `get_format_mapping()`. Each buffer gets its index as cookie and is added to the request with the same index.
9. **Waitable:** the `RequestHandler` is added to the node's default callback group.
10. **`camera_info`:** if `camera_info_name` is not empty, creates a `CameraInfoManager` and a `camera_info` publisher. They're used through the frame callback, so `camera_info` gets exactly the image stamp.
11. **Start:** connects `camera->requestCompleted` to `RequestHandler::handle`, then `camera->start()` and queues all requests.

The destructor calls `camera->stop()` and `camera->release()`.

## Frame flow and threads

```
libcamera thread                         ROS executor thread
────────────────                         ───────────────────
requestCompleted
  └─ RequestHandler::handle()
       ctx.waiting = true
       waiting_requests++
       gc->trigger() ───────────────────► RequestHandler::execute()
                                            for each request with waiting:
                                              header (stamp, frame_id)
                                              StreamHandler::publish_buffer()   ← image published here
                                              callback(stamp)                   ← camera_info published here
                                              request->reuse(ReuseBuffers)
                                              controls_handler->update_request()
                                              camera->queueRequest()
```

- `handle()` runs on libcamera's thread and does no ROS work. It only marks the request and triggers a guard condition.
- All conversion and publishing runs in `execute()` on the executor thread that serves the node's default callback group.
- A request goes back to the camera only after its buffers were published. If publishing is slower than the camera, all requests end up waiting and libcamera drops frames. No queue builds up.
- `publish_buffer()` reads directly from the `mmap`ed buffer. That's only safe because the request is still held by the node at that point. Never keep a pointer into `BufferContext::data()` after `publish_buffer()` returns.

## Stream handlers and conversions

`FORMAT_MAP` in `convert.cpp` is an `unordered_multimap` from
`libcamera::PixelFormat` to a `FormatMapping`. That's a `std::variant` of
conversion types, each holding the ROS encoding (`ros_format`):

| Conversion type | Handler does | Copies |
|---|---|---|
| `ConvertDirect` | copies the buffer unchanged into `sensor_msgs/Image`, `step` = libcamera stride | whole buffer |
| `ConvertCompressed` | copies the buffer into `sensor_msgs/CompressedImage` on `<topic>/compressed` | whole buffer |
| `ConvertDecode` | `cv::imdecode` (MJPEG) directly into the message memory as `bgr8` | decoded image |
| `ConvertLuma` | copies the first (Y) plane of planar/semi-planar YUV as `mono8`, `step` = stride | `stride * height` |
| `ConvertPackedLuma` | takes every second byte from `y_offset` of each row of packed 4:2:2 YUV as `mono8`, `step` = width | `width * height` |

`get_format_mapping(fmt, target_format)` returns the first entry for `fmt`
whose `ros_format` equals `target_format`. With an empty `target_format` it
returns just the first entry, so **the order in `FORMAT_MAP` is the default**.
For example, `MJPEG` decodes to `bgr8` unless `target_format: jpeg` is set.

`create_stream_handler()` passes the mapping to `std::visit` with
`StreamFactory`, which creates the matching `StreamHandlerImpl<T>`.

All handlers publish a `std::unique_ptr` message with `SensorDataQoS` (best
effort, depth 5). Within one container with `use_intra_process_comms`, the
message then reaches subscribers without another copy. The copy out of the
libcamera buffer is still always made, so this node isn't zero-copy.

### Adding a pixel format

- **The format fits an existing conversion type** (e.g. another planar YUV format → `mono8`): add one line to `FORMAT_MAP`, e.g. `luma(lc::YUV422, ros::MONO8)`. Nothing else is needed. The startup log and the error message pick it up automatically.
- **A new kind of conversion:**
  1. Add a struct derived from `ConvertCommon` in [`convert.hpp`](include/tuw_camera/convert.hpp), with any extra fields it needs (like `y_offset`).
  2. Add it to the `FormatMapping` variant.
  3. Add a helper function and the entries in `FORMAT_MAP`.
  4. Specialize `StreamHandlerImpl<YourConvert>` in `stream_handler.cpp`. The constructor creates the publisher and checks `ros_format`. `publish_buffer()` converts and publishes.

  `StreamFactory` is a template, so it needs no change. The compiler reports a missing specialization.
- **Update the docs:** add the format to the table in README.md ([Supported pixel/target formats](README.md#supported-pixeltarget-formats)).

Remember that libcamera names formats as one little-endian integer, so
`RGB888` is stored as B, G, R in memory, which is ROS `bgr8`. See the comment
above `FORMAT_MAP`.

## Timestamps

libcamera's buffer timestamp (`buffer->metadata().timestamp`) is kernel
`CLOCK_MONOTONIC`, which is `std::chrono::steady_clock` in user space. The
`RequestHandler` constructor measures once:

```
time_offset = node clock now() - steady_clock::now()
```

Every frame gets `header.stamp = time_offset + buffer timestamp`. So the stamp
is the capture time (start of exposure as the driver reports it), not the
publish time.

- **Computed once:** it's never recomputed. If the system clock is adjusted later (NTP, setting the time on the Pi after boot), the stamps are off by that jump until the node restarts.
- **Uses the node clock:** with `use_sim_time:=true` the offset is computed against the sim clock at startup, which gives meaningless stamps for a real camera. Run the capture node with wall time.
- **Delay check:** the debug log (`--log-level debug`) prints the delay between the stamp and publishing for each request (`processing delay`).

## Camera controls

`CameraControlsHandler` declares one parameter `controls.<Name>` for each
control the camera reports, with libcamera's default as its value. Array
controls are skipped. Rectangle and Size become integer arrays
(`[x, y, w, h]`, `[w, h]`).

Changing a control at runtime:

1. The `on_set_parameters` callback converts the value, stores it in `current_controls` under `controls_mutex`, and increments `update_seq`.
2. Each request remembers which `update_seq` it last got (`control_seq`). In `execute()`, before a request is queued again, `update_request()` copies **all** current controls into it if its sequence is out of date.

So a change takes effect on the next request that is queued again, which is
at most one round through all requests (a few frames). Each such update logs
all controls at INFO level.

## TransportNode

The node lists all `image_transport` publisher plugins through pluginlib,
drops `raw`, and declares the standard parameter
`<topic>.enable_pub_plugins` with that list. The name is the resolved
`image` topic relative to the namespace, with `/` replaced by `.`. It then
subscribes to `image` (best effort) and republishes each message through an
`image_transport` publisher on the same base topic. `CaptureNode` already
publishes the raw image, so this only adds `image/compressed`, `image/zstd`
and so on.

## Build, style and debugging

```bash
colcon build --packages-select tuw_camera --symlink-install
colcon test --packages-select tuw_camera && colcon test-result --verbose
```

- **Language and libraries:** C++20, because of `std::span`. libcamera is found with pkg-config (`PkgConfig::LibCamera`), OpenCV only for `ConvertDecode`.
- **Style:** `ament_uncrustify` with a line length of 200, plus `ament_lint_common`. The copyright check and cpplint are switched off in `CMakeLists.txt`. There are no unit tests, only the linters.
- **Debug logging:** `--ros-args --log-level debug` on `camera_capture`, or uncomment `ros_arguments` in [`composed.launch.py`](launch/composed.launch.py). Logs every request with its thread id.
- **gdb:** uncomment `prefix='gdbserver :2222'` in `composed.launch.py` and attach from the IDE.
- **Quick test without a container:** `ros2 launch tuw_camera demo.launch.py view_launch:=true`.

## Known issues

Found while writing these notes, not fixed yet:

- **Frame order:** `execute()` walks the requests by index, not by completion order. If several requests are waiting at once (the executor was busy), they can be published out of order. Subscribers with depth 1 may then see a newer frame followed by an older one.
- **`ConvertDirect` and `ConvertCompressed` copy the whole mapped buffer:** that's the end of the last plane, which can be larger than `stride * height` (padding) or, for MJPEG, larger than the JPEG data. Most consumers don't mind, but `data.size()` isn't exactly `step * height`.
- **`ConvertDecode` doesn't check the decoded size:** if `imdecode` returns a different size or reallocates `dst`, only an `assert` catches it, and that's off in release builds.
