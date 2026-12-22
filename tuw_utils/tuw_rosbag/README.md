# tuw_rosbag

Play, record and compress rosbags.

The bags are stored in [`rosbag/`](rosbag) of this **source** folder, one folder per bag (MCAP file plus
`metadata.yaml`). This only works if the workspace is built with `colcon build --symlink-install`; otherwise
the bags end up in the install space. Bags are not committed: `.gitignore` keeps only `rosbag/.gitkeep`.

| Tool | Command |
|---|---|
| [Play](#play) | `ros2 launch tuw_rosbag play.launch.py` |
| [Record](#record) | `ros2 launch tuw_rosbag record.launch.py` |
| [Compress](#compress) | `ros2 run tuw_rosbag compress_bag.py <bag>` |
| Inspect | `ros2 bag info rosbag/<bag>` |

## Play

```bash
ros2 launch tuw_rosbag play.launch.py                         # newest bag in rosbag/
ros2 launch tuw_rosbag play.launch.py bag:=p1a_2026-12-11_16-12-37
ros2 launch tuw_rosbag play.launch.py rate:=0.5 loop:=true
```

| Argument | Default | Description |
|---|---|---|
| `bag` | newest bag in `bag_dir` | bag name in `bag_dir` or an absolute path |
| `rate` | `1.0` | playback speed |
| `loop` | `false` | play the bag in a loop |
| `clock` | `auto` | publish `/clock` from the bag time. `auto`: only if the bag has no `/clock` of its own (real robot bags); `true` / `false` force it on / off |
| `bag_dir` | `rosbag/` of this package | folder with the bags |

Start all other nodes with `use_sim_time:=true`, so they follow the bag time. Bags from the simulation contain
`/clock`. Bags from the real robot don't, so the player publishes it (`clock:=auto`).

With `loop:=true` the time jumps back to the start of the bag at every loop. Nodes on sim time notice this
(tf2 clears its buffer, filters see a negative time step), so restart them or reset them after each loop.

## Record

```bash
ros2 launch tuw_rosbag record.launch.py                       # topic set 'default' of /p1a
ros2 launch tuw_rosbag record.launch.py namespace:=p2a
ros2 launch tuw_rosbag record.launch.py topic_set:=camera
ros2 launch tuw_rosbag record.launch.py topic_set:=top_cam bag_name:=top_cam_1
ros2 launch tuw_rosbag record.launch.py bag_name:=my_run
ros2 launch tuw_rosbag record.launch.py all:=true             # every topic
```

Stop the recording with Ctrl+C.

| Argument | Default | Description |
|---|---|---|
| `namespace` | `p1a` | namespace of the relative topics, e.g. `camera/image_raw` → `/p1a/camera/image_raw` |
| `topic_set` | `default` | which topics to record, see below |
| `all` | `false` | `true` records every topic, `topic_set` is ignored |
| `bag_name` | `<namespace>_<date>_<time>` | name of the bag folder |
| `bag_dir` | `rosbag/` of this package | folder the bag is written to |

| `topic_set` | Topics (without a leading `/` they get the namespace) |
|---|---|
| `default` | same as `marker_camera` |
| `marker_camera` | `/clock tf tf_static robot_description camera/image_raw camera/camera_info ground_truth/pose marker/detection` |
| `camera` | `/clock tf tf_static robot_description camera/image_raw camera/camera_info ground_truth/pose` |
| `top_cam` | `/camera/image/compressed /camera/camera_info` (top camera, jpeg images, `namespace` has no effect on the topics) |
| `top_cam_raw` | `/camera/image /camera/camera_info` (top camera, lossless, about 8 MB per 4K `mono8` image) |

The sets are defined in [`launch/record.launch.py`](launch/record.launch.py) (`TOPICS_MARKER_CAMERA`,
`TOPICS_CAMERA`, `TOPICS_TOP_CAM`, `TOPICS_TOP_CAM_RAW`, `TOPIC_SETS`). Topics that are not published are simply missing from the bag: on the real robot
there is no `/clock` and no `ground_truth/pose`.

`camera/image_raw` is uncompressed, about 1.3 MB per frame at 1536x864 `mono8`. At the camera's 30 Hz a bag
grows by about 2.2 GB per minute (`p1a_2026-12-11_16-12-37`: 3.7 GB in 100 s). [Compress](#compress) the bag
afterwards.

## Compress

[`scripts/compress_bag.py`](scripts/compress_bag.py) compresses bags with zstd (MCAP chunk compression),
optionally with the images as jpeg or png. The result is still a normal MCAP bag: `ros2 bag play`,
`ros2 bag info` and `play.launch.py` read it directly, nothing has to be unpacked.

```bash
ros2 run tuw_rosbag compress_bag.py p1a_2026-12-11_16-12-37             # lossless -> p1a_2026-12-11_16-12-37_zstd
ros2 run tuw_rosbag compress_bag.py p1a_2026-12-11_16-12-37 --replace   # replaces the original
ros2 run tuw_rosbag compress_bag.py --all --replace                      # every bag in rosbag/ not compressed yet
ros2 run tuw_rosbag compress_bag.py p1a_2026-12-11_16-12-37 --images png                 # lossless -> ..._png
ros2 run tuw_rosbag compress_bag.py p1a_2026-12-11_16-12-37 --images jpeg --quality 90   # lossy -> ..._jpeg90
```

| Option | Default | Description |
|---|---|---|
| `bags` | | bag names in `--bag-dir`, or paths to bags |
| `--all` | | every bag in `--bag-dir` |
| `--images` | `keep` | `keep`: images unchanged; `png`: lossless; `jpeg`: lossy, smallest (see below) |
| `--quality` | `90` | jpeg quality 1..100 |
| `--profile` | `zstd_small` | `zstd_small`: smallest file; `zstd_fast`: much faster, slightly larger |
| `--replace` | | replace the original instead of writing `<bag>_zstd` / `_png` / `_jpeg<quality>` |
| `--output-dir` | next to the original | folder for the new bag, not with `--replace` |
| `--force` | | also compress bags already compressed by this script |
| `--bag-dir` | `rosbag/` of this package | folder with the bags |

A real robot bag (1.2 GB, `mono8` images) with the default `--profile zstd_small`:

| `--images` | Images in the new bag | Lossless | Size | Time |
|---|---|---|---|---|
| `keep` | unchanged `sensor_msgs/Image` | yes | 448 MB (36 %) | 385 s |
| `png` | `CompressedImage` (png) on `<topic>/compressed` | yes | 462 MB (37 %) | 73 s |
| `jpeg` | `CompressedImage` (jpeg) on `<topic>/compressed` | no | 121 MB (10 %) | 15 s |

Images from the simulation compress much better, to a few percent.

**Topics with `png` and `jpeg`.** Every `sensor_msgs/Image` topic `<topic>` is replaced by a
`sensor_msgs/CompressedImage` topic `<topic>/compressed`, in the format of `image_transport`'s compressed
plugin (e.g. `mono8; jpeg compressed mono8`). Nodes have to subscribe through the `compressed` transport. 
Other topics (`camera_info`, `tf`, …) stay unchanged.

**Which mode?**
- Use `keep` if nodes have to read `image_raw` unchanged.
- Use `png` for lossless with compressed images: about the same size as `keep`, in a fifth of the time.
- Use `jpeg` for archiving or sharing. JPEG artifacts can move detected marker corners slightly, so use a
  lossless bag for tuning noise parameters.

**Safety.**
- The new bag is first written to a hidden folder `.compressing/`, so an interrupted run never leaves a half bag
  under the final name.
- It is then checked: same topics (after the renaming) and same message count per topic. Only then does
  `--replace` delete the original.
- `--replace` keeps the original's modification time, so `play.launch.py` still picks the newest recording.

**Already compressed bags.** They are marked in `metadata.yaml` (`custom_data: tuw_rosbag.compression`, e.g.
`zstd_small+jpeg90`; bags marked `imr_rosbag.compression` by the former package name count as well) and skipped
by later runs. Use `--force` to compress them again.

The progress (percent of the bag time, elapsed and remaining time) is updated in place on a terminal and
printed every 10 % otherwise.
