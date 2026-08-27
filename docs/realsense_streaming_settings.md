# RealSense (D405) Streaming Settings — `run_pipeline_realsense.sh`

What resolution/FPS/format the two end-effector-mounted RealSense D405
cameras (`realsense_1`, `realsense_2`) actually stream at when the
Masterthesis-vision RealSense pipeline is brought up
(`~/Masterthesis-vision/scripts/launch_host_realsense.sh` →
`scripts/launch_pipeline_realsense.sh`).

## Where the cameras are actually started

`launch_host_realsense.sh` runs:

```
ros2 launch mv_launch zed_realsense_trio.launch.py \
    cam1_serial:=<zed serial> rs1_serial:=<rs1 serial> rs2_serial:=<rs2 serial>
```

`launch/zed_realsense_trio.launch.py` in **this repo** includes
`realsense2_camera`'s own `rs_launch.py` once per device (matched by serial
number), with these launch arguments for each of `realsense_1` /
`realsense_2`:

```python
launch_arguments={
    "camera_namespace": "realsense_1",   # or "realsense_2"
    "camera_name": "camera",
    "serial_no": ["'", rs1_serial, "'"],  # default 260522275434 / 260322275185
    "enable_color": "true",
    "enable_depth": "true",
    "align_depth.enable": "true",
    "publish_tf": "true",
    "config_file": info_qos_override,     # config/realsense_info_qos_override.yaml
}
```

No `rgb_camera.color_profile` / `depth_module.depth_profile` /
`depth_module.color_profile` is passed. `rs_launch.py` defaults all three to
`'0,0,0'` ("no explicit width/height/fps requested"), so
`realsense2_camera`'s `ProfileManager::getDefaultProfiles()` falls back to
whatever stream profile **librealsense itself flags as `is_default()`** for
that stream on the D405 — i.e. an SDK/firmware default, not a value chosen by
this repo or by Masterthesis-vision.

`config/realsense_camera_bandwidth.yaml` (640×480@30, in Masterthesis-vision)
describes a "bandwidth optimized" profile but is **not referenced by any
launch file, script, or Python module** in either repo — it's stale/unused.
The numbers below are the actual live default, not that file's.

## Measured live settings (verified 2026-08-20)

Both D405 units were plugged in; `realsense_1`'s driver was started standalone
with the exact production launch arguments above and its topics inspected
directly:

| Stream | Resolution | Format | FPS |
|---|---|---|---|
| `color/image_raw` | 848×480 | `rgb8` | ~30.0 Hz (measured 29.8–30.0) |
| `depth/image_rect_raw` | 848×480 | `16UC1` (Z16) | ~30.0 Hz (measured 29.97–30.02) |
| `aligned_depth_to_color/image_raw` | 848×480 | `16UC1` | same as depth (reprojected onto color grid) |

`aligned_depth_to_color/camera_info` reports the same intrinsics as
`color/camera_info` (since `align_depth.enable:=true` reprojects depth onto
the color sensor's pixel grid) — confirmed identical `k`/`d` between the two
topics.

Sample live color intrinsics (D405 factory calibration for the 848×480
profile, serial `260322275185`, firmware `5.17.0.10`):

```
width: 848, height: 480
fx: 437.42, fy: 436.81, ppx: 427.52, ppy: 238.64
distortion_model: plumb_bob (Brown-Conrady)
d: [-0.0553, 0.0611, 0.000408, 0.0000348, -0.0209]
```

The D405 supports far higher rates at these and other resolutions (up to
90 Hz at 848×480, higher framerates at 640×480 and below — see
`rs-enumerate-devices -c`), but none of that is requested; 848×480@30 is
simply what the SDK marks as default on this hardware/firmware combination.

## Rectification (color/depth both get rectified downstream)

The D405 color sensor has real (non-zero) Brown-Conrady distortion —
unlike the ZED, which rectifies in-SDK before publishing. This repo's
`zed_realsense_trio.launch.py` therefore runs one `image_proc::RectifyNode`
composable-node container per RealSense camera:

- `camera/color/image_raw` → `camera/color/image_rect` (bilinear, `interpolation: 1`)
- `camera/aligned_depth_to_color/image_raw` → `camera/aligned_depth_to_color/image_rect`
  (nearest-neighbor, `interpolation: 0`, to avoid inventing blended
  foreground/background depth values at silhouettes)

Both rectify nodes read `P` from the *raw* (unrectified) `camera_info`
topics — `camera/color/camera_info` / `camera/aligned_depth_to_color/camera_info`
— which is why the pipeline's grabber (`multicam_grabber_realsense.py` in
Masterthesis-vision) subscribes to the rectified image topics but the raw
`camera_info` topics for `K`.

## QoS override

`color_info_qos` / `depth_info_qos` are forced to `SYSTEM_DEFAULT` via
`config/realsense_info_qos_override.yaml` (passed through `rs_launch.py`'s
`config_file`, since those two parameter names aren't in `rs_launch.py`'s
`configurable_parameters` allowlist and get silently dropped if passed as an
ordinary launch argument). Without this, `color_info_qos`/`depth_info_qos`
default to `DEFAULT` (RELIABLE+VOLATILE) while the image topics themselves
default to `SYSTEM_DEFAULT` (RELIABLE+TRANSIENT_LOCAL) — a durability
mismatch that silently starves the `image_proc::RectifyNode`s of
`CameraInfo` (their `message_filters` sync never fires, so `image_rect`
never publishes).

## How to re-verify

```bash
source /opt/ros/humble/setup.bash
ros2 launch mv_launch zed_realsense_trio.launch.py   # or launch_host_realsense.sh
ros2 topic echo /realsense_1/camera/color/camera_info --once
ros2 topic hz /realsense_1/camera/color/image_raw
ros2 topic hz /realsense_1/camera/aligned_depth_to_color/image_raw
# or, without ROS running at all:
rs-enumerate-devices -c
```

See also `docs/realsense_intrinsics.md` in `~/Masterthesis-vision` for the
full driver → topic → pipeline intrinsics trace (this doc summarizes and
empirically confirms the same finding from the `mv_launch` side).
