# Topics Consumed by the RealSense Pipeline (`run_pipeline_realsense.sh`)

What ROS topics `run_pipeline_track_multicam_realsense.py` (started by
`~/Masterthesis-vision/scripts/launch_pipeline_realsense.sh`) actually
subscribes to, end to end, once the host camera stack
(`scripts/launch_host_realsense.sh` → `ros2 launch mv_launch
zed_realsense_trio.launch.py`, this repo) is up. Companion to
`docs/realsense_streaming_settings.md` (what the RealSense drivers publish);
this doc covers what the tracker reads.

## Where this is defined

`ALL_CAMERAS` in
`src/perception/ros/learn_runners/run_pipeline_track_multicam_realsense.py`
(Masterthesis-vision) is a fixed, non-sliced list of three
`DynamicCameraTopics` entries — one static camera (`zed2i_1`) and two
dynamic, end-effector-mounted cameras (`realsense_1`, `realsense_2`).
`--num-cameras` must equal `3` (`select_cameras()` raises otherwise; this is
also why `COMMON_ARGS` in `launch_pipeline_realsense.sh` hardcodes
`--num-cameras 3`). `MultiCamGrabberRealsense`
(`src/perception/ros/multicam_grabber_realsense.py`) is the node that
actually opens these subscriptions.

## Per-camera topic map

| cam_id | RGB image | RGB `camera_info` | Depth image | Depth `camera_info` | Flange pose (dynamic only) |
|---|---|---|---|---|---|
| `zed2i_1` (static) | `/zed2i_1/zed_node/rgb/color/rect/image` | `/zed2i_1/zed_node/rgb/color/rect/image/camera_info` | `/zed2i_1/zed_node/depth/depth_registered` | `/zed2i_1/zed_node/depth/depth_registered/camera_info` | — |
| `realsense_1` (dynamic, left arm) | `/realsense_1/camera/color/image_rect` | `/realsense_1/camera/color/camera_info` | `/realsense_1/camera/aligned_depth_to_color/image_rect` | `/realsense_1/camera/aligned_depth_to_color/camera_info` | `/left/ee_pose` |
| `realsense_2` (dynamic, right arm) | `/realsense_2/camera/color/image_rect` | `/realsense_2/camera/color/camera_info` | `/realsense_2/camera/aligned_depth_to_color/image_rect` | `/realsense_2/camera/aligned_depth_to_color/camera_info` | `/right/ee_pose` |

Message types: `sensor_msgs/msg/Image` (RGB + depth), `sensor_msgs/msg/CameraInfo`
(the `*_info` columns), `geometry_msgs/msg/PoseStamped` (flange pose topics).

Notes:

- **RGB/depth images are the *rectified* topics** (`.../image_rect`), produced
  by the per-camera `image_proc::RectifyNode` pair this repo's
  `zed_realsense_trio.launch.py` starts (see
  `docs/realsense_streaming_settings.md`). The ZED's `rect/image` is
  rectified in-SDK; the RealSense's is rectified by those composable nodes.
- **`camera_info` topics are the *raw* (unrectified) ones**, deliberately —
  for a monocular stream with `Tx=Ty=0`, the raw `CameraInfo`'s `K`/`P` is
  already the correct intrinsics for the rectified image, and there is no
  separate "rectified camera_info" topic to subscribe to instead.
- **Depth is the aligned-to-color stream** (`aligned_depth_to_color/...`),
  so it shares the color sensor's intrinsics/pixel grid — same reason the
  ZED's `depth_registered` (not raw depth) is used.
- `realsense_1`'s flange pose comes from `/left/ee_pose` (`robot_base_key:
  "robot_a"`), `realsense_2`'s from `/right/ee_pose` (`robot_base_key:
  "robot_b"`) — both published by this repo's two `flange_pose_publisher`
  nodes (`zed_realsense_trio.launch.py`, 30 Hz each), which look up
  `lbr_one_link_0 → lbr_one_link_ee` / `lbr_two_link_0 → lbr_two_link_ee` via
  tf2 and republish as `PoseStamped`. `zed2i_1` is static (fixed extrinsic
  from `config/camera_extrinsics_realsense.yaml`, Masterthesis-vision), so it
  has no flange pose topic and isn't gated on tf2 being live.

## Subscription QoS

Every subscription `MultiCamGrabberRealsense` opens (RGB, depth, both
`camera_info` topics, and both flange pose topics) uses the same profile,
`qos_profile_sensor_data_low_latency`
(`src/perception/ros/qos_profiles.py`, Masterthesis-vision):

```python
QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
```

BEST_EFFORT + KEEP_LAST(1): the grabber only ever wants the latest frame per
topic, not a backlog — matches the QoS override documented in
`docs/realsense_streaming_settings.md` (that one fixes the RealSense
driver's `*_info` *publisher* durability; this is the *subscriber* side, and
is independent of it — BEST_EFFORT subscribers connect to RELIABLE or
BEST_EFFORT publishers alike).

## Readiness gating

`MultiCamGrabberRealsense.ready()` requires, for every camera in
`ALL_CAMERAS`: a buffered depth image + depth `camera_info`, a buffered RGB
image + RGB `camera_info`, and — for `realsense_1`/`realsense_2` only — a
flange pose no older than `flange_pose_max_age_s` (default `0.25s`). Until
all three cameras satisfy this, `get_latest_views()` returns `None` and the
pipeline stays idle. This is why `docs/getting_started_realsense.md`
(Masterthesis-vision) has you bring up `lbr_link_0 → lbr_link_ee` tf (real
robot or a static-transform stand-in) *before* the two RealSense cameras can
ever be marked ready.

## Control-plane services (not topics, but also consumed at runtime)

Not sensor data, but part of the same runtime picture — the pipeline node
(`foundationpose_tracker`) exposes two services that
`src/perception/ros/tracking_keyboard_control.py` (window `keys` in the
`launch_pipeline_realsense.sh` tmux session) calls:

| Service | Type | Purpose |
|---|---|---|
| `/foundationpose_tracker/set_tracking_active` | `std_srvs/srv/SetBool` | `s`/`x` — start/stop tracking without reloading models |
| `/foundationpose_tracker/reset_tracking` | `std_srvs/srv/Trigger` | `r` — clear tracking state without stopping |

## How to re-verify

```bash
source /opt/ros/humble/setup.bash
ros2 launch mv_launch zed_realsense_trio.launch.py   # or launch_host_realsense.sh
ros2 topic list | grep -E "realsense_[12]|zed2i_1|ee_pose"
ros2 topic info /realsense_1/camera/color/image_rect -v   # confirm publisher/subscriber counts + QoS
ros2 topic hz /left/ee_pose /right/ee_pose             # should be ~30 Hz once tf2 is live
```
