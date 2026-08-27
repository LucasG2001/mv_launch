from __future__ import annotations

import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory


def generate_launch_description() -> LaunchDescription:
    """1 static ZED2i + 2 end-effector-mounted RealSense cameras.

    Mirrors zed2i_pair.launch.py for the ZED camera (same override yaml,
    same include pattern), and includes realsense2_camera's own rs_launch.py
    once per RealSense device, matched by serial number so the same physical
    camera always comes up as the same cam_id regardless of USB enumeration
    order. Topic names produced here (namespace/name = realsense_1 /
    realsense_2) must match ALL_CAMERAS in
    run_pipeline_track_multicam_realsense.py.

    Also starts TWO flange_pose_publisher instances, one per arm of the
    dual-LBR rig: realsense_1 is bolted to the LEFT arm and realsense_2 to
    the RIGHT arm (see ALL_CAMERAS in run_pipeline_track_multicam_realsense.py
    for that mapping and which robot_bases.yaml key each corresponds to).
    This is a dual-arm bringup (lbr_dual_arm_bringup, robot_description
    built from lbr_dual_arm_description/urdf/lbr_dual_arm.xacro), which
    prefixes every link with the per-arm robot_name -- there is no plain
    "lbr_link_0"/"lbr_link_ee" frame, only "lbr_one_link_0"/"lbr_one_link_ee"
    (left) and "lbr_two_link_0"/"lbr_two_link_ee" (right). Each publisher
    does a tf2 lookup of its own arm's base->flange transform and republishes
    it as geometry_msgs/PoseStamped on /left/ee_pose or /right/ee_pose. This
    is what the pipeline's MultiCamGrabberRealsense composes with each
    RealSense camera's static camera-to-flange offset to get its live
    camera-to-base extrinsic. Requires the dual-arm hardware.launch.py (e.g.
    `ros2 launch lbr_dual_arm_bringup hardware.launch.py`) already running so
    robot_state_publisher + joint_state_broadcaster are publishing tf for
    both arms.

    Usage:
      ros2 launch mv_launch zed_realsense_trio.launch.py \
          rs1_serial:=<serial> rs2_serial:=<serial>

    Serial numbers are PLACEHOLDERS below (empty string = "first device
    found", which is fine with exactly one RealSense attached but will not
    reliably distinguish two). Find real serials once both cameras are
    plugged in via: rs-enumerate-devices | grep Serial
    """
    cam1_model = LaunchConfiguration("cam1_model")
    cam1_name = LaunchConfiguration("cam1_name")
    cam1_serial = LaunchConfiguration("cam1_serial")

    rs1_serial = LaunchConfiguration("rs1_serial")
    rs2_serial = LaunchConfiguration("rs2_serial")

    left_flange_base_frame = LaunchConfiguration("left_flange_base_frame")
    left_flange_frame = LaunchConfiguration("left_flange_frame")
    left_flange_pose_topic = LaunchConfiguration("left_flange_pose_topic")

    right_flange_base_frame = LaunchConfiguration("right_flange_base_frame")
    right_flange_frame = LaunchConfiguration("right_flange_frame")
    right_flange_pose_topic = LaunchConfiguration("right_flange_pose_topic")

    zed_wrapper_share = get_package_share_directory("zed_wrapper")
    zed_launch = f"{zed_wrapper_share}/launch/zed_camera.launch.py"

    realsense_share = get_package_share_directory("realsense2_camera")
    rs_launch = f"{realsense_share}/launch/rs_launch.py"

    override_path = "/home/pdzuser/zed_ros2_ws/src/mv_launch/config/zed_override_native.yaml"

    cam1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(zed_launch),
        launch_arguments={
            "camera_model": cam1_model,
            "serial_number": cam1_serial,
            "camera_name": cam1_name,
            "ros_params_override_path": override_path,
            # zed_camera.launch.py hard-overrides pos_tracking.publish_tf/
            # publish_map_tf from these launch arguments regardless of the
            # override yaml (default 'true' either way) -- zed2i_1 is
            # static and the pipeline doesn't consume odom->camera_link or
            # map->odom tf, so disable both here to match
            # pos_tracking_enabled: false in zed_override_native.yaml.
            "publish_tf": "false",
            "publish_map_tf": "false",
        }.items(),
    )

    # Starting the ZED at the same instant as the two RealSense includes races
    # their USB device init against sl::Camera::open() and reliably fails with
    # "CAMERA NOT DETECTED", even though the ZED opens fine standalone (with
    # the RealSense cameras already streaming) or after the RealSense nodes
    # have finished their own startup. Delaying the ZED include lets the
    # RealSense USB enumeration/config settle first.
    cam1_delayed = TimerAction(period=4.0, actions=[cam1])

    # Aligned depth so depth/rgb share one camera_info and pixel grid, same
    # as the ZED's depth_registered stream. Topics land under
    # /realsense_1/camera/... and /realsense_2/camera/... to match
    # ALL_CAMERAS in the realsense pipeline runner.
    # color_qos/depth_qos default to SYSTEM_DEFAULT (RELIABLE+TRANSIENT_LOCAL
    # under this RMW), but color_info_qos/depth_info_qos default to DEFAULT
    # (RELIABLE+VOLATILE) -- a durability mismatch between the image and its
    # sibling camera_info topic on the SAME node. That's harmless for direct
    # subscribers (they just take whatever a topic offers), but the
    # image_proc RectifyNode below mirrors the image topic's QoS for BOTH
    # its image and camera_info subscriptions, so it ends up requesting
    # TRANSIENT_LOCAL camera_info against a VOLATILE-only publisher. DDS
    # matches durability strictly, so that pairing silently delivers zero
    # CameraInfo messages -- the rectify node's message_filters sync then
    # never fires, image_rect never gets published, and every downstream
    # consumer (multicam_grabber_realsense, FoundationPose) sits idle
    # forever waiting for frames that will never arrive. Force the *_info
    # QoS to match the image QoS so publisher and subscriber durability
    # line up.
    #
    # NOTE: color_info_qos/depth_info_qos can't be passed as ordinary
    # launch_arguments here -- rs_launch.py's configurable_parameters
    # allowlist doesn't include those two names, so any value passed that
    # way is silently dropped before it reaches the node (confirmed live:
    # `ros2 param get /realsense_1/camera color_info_qos` stayed "DEFAULT"
    # with the launch_arguments version of this fix). rs_launch.py's
    # config_file mechanism bypasses the allowlist -- params_from_file is
    # merged into the node's parameters unconditionally, only the
    # (non-blocking) unsupported-parameter warning is allowlist-gated -- so
    # route the override through config_file instead. See
    # config/realsense_info_qos_override.yaml (flat key: value, no
    # ros__parameters wrapper -- matches realsense2_camera's own
    # examples/launch_params_from_file/config/config.yaml).
    info_qos_override = os.path.join(
        get_package_share_directory("mv_launch"),
        "config",
        "realsense_info_qos_override.yaml",
    )

    # Pin the stream profile explicitly instead of leaving it '0,0,0'
    # ("SDK default"). This is the same 848x480@30 librealsense already
    # picks as default on the D405 (verified live, see
    # docs/realsense_streaming_settings.md) -- pinning it just makes that
    # resolution/fps reproducible instead of implicit, it does not change
    # what's currently published.
    RS_PROFILE = "848,480,30"

    realsense_1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rs_launch),
        launch_arguments={
            "camera_namespace": "realsense_1",
            "camera_name": "camera",
            "serial_no": ["'", rs1_serial, "'"],
            "enable_color": "true",
            "enable_depth": "true",
            "align_depth.enable": "true",
            "publish_tf": "true",
            "config_file": info_qos_override,
            "rgb_camera.color_profile": RS_PROFILE,
            "depth_module.depth_profile": RS_PROFILE,
        }.items(),
    )

    realsense_2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rs_launch),
        launch_arguments={
            "camera_namespace": "realsense_2",
            "camera_name": "camera",
            "serial_no": ["'", rs2_serial, "'"],
            "enable_color": "true",
            "enable_depth": "true",
            "align_depth.enable": "true",
            "publish_tf": "true",
            "config_file": info_qos_override,
            "rgb_camera.color_profile": RS_PROFILE,
            "depth_module.depth_profile": RS_PROFILE,
        }.items(),
    )

    # The D405 color sensor has real (non-zero) Brown-Conrady distortion —
    # realsense2_camera does not rectify it, unlike the ZED wrapper's
    # rgb/color/rect/image (rectified in the ZED SDK before publishing). We
    # rectify it here with image_proc so every consumer of RealSense RGB
    # (SAM, DINO, FoundationPose, visualizers — all fed through View.rgb,
    # see src/perception/view.py) sees undistorted pixels, matching what
    # they already get from the ZED.
    #
    # aligned_depth_to_color is registered to the *distorted* color pixel
    # grid and its camera_info carries the same color distortion
    # coefficients (realsense2_camera derives it from the color intrinsics).
    # We rectify it too, through its own RectifyNode instance fed those same
    # coefficients, so color/image_rect and aligned_depth_to_color/image_rect
    # land back on one shared rectified pixel grid/intrinsics — required
    # because MultiCamGrabberRealsense backprojects depth using the DEPTH
    # camera_info's K (see _K_depth in multicam_grabber.py), so that K must
    # describe the same rectified grid depth/rgb are both now in.
    #
    # interpolation:=0 (cv::INTER_NEAREST) on the depth rectify node avoids
    # inventing blended foreground/background depth values along object
    # silhouettes; any pixels that land out-of-frame after undistortion
    # become NaN/invalid and are simply dropped from that camera's point
    # cloud — with 3 cameras fusing together this is a non-issue.
    def _rectify_container(cam_namespace: str) -> ComposableNodeContainer:
        return ComposableNodeContainer(
            name=f"{cam_namespace}_rectify_container",
            namespace=cam_namespace,
            package="rclcpp_components",
            executable="component_container",
            composable_node_descriptions=[
                ComposableNode(
                    package="image_proc",
                    plugin="image_proc::RectifyNode",
                    name="rectify_color_node",
                    namespace=cam_namespace,
                    remappings=[
                        ("image", "camera/color/image_raw"),
                        ("camera_info", "camera/color/camera_info"),
                        ("image_rect", "camera/color/image_rect"),
                        # image_transport's ROS2 remap only rewrites the exact
                        # topic name given above ("image_rect"); it does NOT
                        # propagate to the compressed/compressedDepth/theora
                        # sibling topics that the transport plugins publish
                        # alongside it. Without these explicit remaps, both
                        # this node and rectify_aligned_depth_node advertise
                        # their sub-transports under the same unremapped
                        # "<namespace>/image_rect/..." name and collide.
                        ("image_rect/compressed", "camera/color/image_rect/compressed"),
                        ("image_rect/compressedDepth", "camera/color/image_rect/compressedDepth"),
                        ("image_rect/theora", "camera/color/image_rect/theora"),
                    ],
                    parameters=[{"interpolation": 1}],
                ),
                ComposableNode(
                    package="image_proc",
                    plugin="image_proc::RectifyNode",
                    name="rectify_aligned_depth_node",
                    namespace=cam_namespace,
                    remappings=[
                        ("image", "camera/aligned_depth_to_color/image_raw"),
                        ("camera_info", "camera/aligned_depth_to_color/camera_info"),
                        ("image_rect", "camera/aligned_depth_to_color/image_rect"),
                        # Same sub-transport remap gap as rectify_color_node
                        # above. compressedDepth (16-bit PNG) is the transport
                        # actually usable for this 16UC1 depth stream;
                        # compressed (JPEG) and theora are 8-bit/color-only
                        # and will simply go unused, but are remapped too so
                        # they don't silently collide with the color node's.
                        ("image_rect/compressed", "camera/aligned_depth_to_color/image_rect/compressed"),
                        ("image_rect/compressedDepth", "camera/aligned_depth_to_color/image_rect/compressedDepth"),
                        ("image_rect/theora", "camera/aligned_depth_to_color/image_rect/theora"),
                    ],
                    parameters=[{"interpolation": 0}],
                ),
            ],
            output="screen",
        )

    realsense_1_rectify = _rectify_container("realsense_1")
    realsense_2_rectify = _rectify_container("realsense_2")

    left_flange_pose_publisher = Node(
        package="mv_launch",
        executable="flange_pose_publisher",
        name="flange_pose_publisher_left",
        parameters=[{
            "base_frame": left_flange_base_frame,
            "flange_frame": left_flange_frame,
            "output_topic": left_flange_pose_topic,
            "publish_rate_hz": 30.0,
        }],
    )

    right_flange_pose_publisher = Node(
        package="mv_launch",
        executable="flange_pose_publisher",
        name="flange_pose_publisher_right",
        parameters=[{
            "base_frame": right_flange_base_frame,
            "flange_frame": right_flange_frame,
            "output_topic": right_flange_pose_topic,
            "publish_rate_hz": 30.0,
        }],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("cam1_model", default_value="zed2i"),
            DeclareLaunchArgument("cam1_name", default_value="zed2i_1"),
            # Whichever physical ZED2i is currently mounted/plugged in;
            # override with cam1_serial:=<serial> if it changes.
            # 2026-08-14: briefly tried 39725782 (didn't fix the bad ZED
            # calibration -- see docs/camera_bandwidth_optimization.md in
            # Masterthesis-vision), reverted back to 33137761 same day.
            DeclareLaunchArgument("cam1_serial", default_value="33137761"),
            # Known RealSense D405 units (see rs-enumerate-devices). Plain
            # values here — the single-quote wrapping that forces
            # realsense2_camera_node's serial_no parameter to load as a
            # string (not int) happens at the "serial_no": [...] site below,
            # not in this default, to avoid double-quoting.
            DeclareLaunchArgument("rs1_serial", default_value="260522275434"),
            DeclareLaunchArgument("rs2_serial", default_value="260322275185"),
            # Dual-arm frame names (lbr_dual_arm_description/urdf/lbr_dual_arm.xacro
            # prefixes every link with the arm's robot_name). See
            # flange_pose_publisher.py docstring for the "these are the pipeline's
            # base frame" assumption this relies on.
            DeclareLaunchArgument("left_flange_base_frame", default_value="lbr_one_link_0"),
            DeclareLaunchArgument("left_flange_frame", default_value="lbr_one_link_ee"),
            DeclareLaunchArgument("left_flange_pose_topic", default_value="/left/ee_pose"),
            DeclareLaunchArgument("right_flange_base_frame", default_value="lbr_two_link_0"),
            DeclareLaunchArgument("right_flange_frame", default_value="lbr_two_link_ee"),
            DeclareLaunchArgument("right_flange_pose_topic", default_value="/right/ee_pose"),
            cam1_delayed,
            realsense_1,
            realsense_2,
            realsense_1_rectify,
            realsense_2_rectify,
            left_flange_pose_publisher,
            right_flange_pose_publisher,
        ]
    )
