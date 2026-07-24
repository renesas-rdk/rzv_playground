# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
#
# Unless otherwise expressly agreed in writing between Renesas and you: 1) you may not use, copy, modify, distribute,
# display, or perform the contents; 2) you may not use any name or mark of Renesas for advertising or publicity
# purposes or in connection with your use of the contents; 3) RENESAS MAKES NO WARRANTY OR REPRESENTATIONS ABOUT THE
# SUITABILITY OF THE CONTENTS FOR ANY PURPOSE; THE CONTENTS ARE PROVIDED "AS IS" WITHOUT ANY EXPRESS OR IMPLIED
# WARRANTY, INCLUDING THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
# NON-INFRINGEMENT; AND 4) RENESAS SHALL NOT BE LIABLE FOR ANY DIRECT, INDIRECT, SPECIAL, OR CONSEQUENTIAL DAMAGES,
# INCLUDING DAMAGES RESULTING FROM LOSS OF USE, DATA, OR PROJECTS, WHETHER IN AN ACTION OF CONTRACT OR TORT, ARISING
# OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THE CONTENTS. Third-party contents included in this file may
# be subject to different terms.
# *********************************************************************************************************************
import os
from typing import List
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
    FrontendLaunchDescriptionSource,
)


def list_to_str(lst, sep=" "):
    return sep.join(map(str, lst))


def launch_setup(context, *args, **kwargs):
    """Setup function to evaluate launch configurations at runtime."""

    # Get launch configurations
    can_interface_value = LaunchConfiguration("can_interface").perform(context)
    include_gripper_value = LaunchConfiguration("include_gripper").perform(context)
    include_probe_tool_value = LaunchConfiguration("include_probe_tool").perform(
        context
    )
    speed_value = LaunchConfiguration("speed").perform(context)
    camera_mode_value = LaunchConfiguration("camera_mode").perform(context)

    # Get package directories
    agilex_piper_pkg_share = get_package_share_directory("agilex_piper_arm_bringup")
    realsense_camera_pkg_share = get_package_share_directory("realsense2_camera")
    charuco_detector_pkg_share = get_package_share_directory("charuco_detector")
    pkg_share = get_package_share_directory("rzv_playground")

    # Load config for realsense camera
    realsense_config = os.path.join(
        pkg_share, "config", "handeyecalibration", "realsense_handeye_config.yaml"
    )

    # =========================================================================
    # 1. Agilex Piper Arm Native Cartesian Control Launch
    # =========================================================================
    # This section provides the complete robot control stack including:
    # - ros2_control_node with hardware interface (native Cartesian mode)
    # - robot_state_publisher for URDF/TF
    # - joint_state_broadcaster
    # - agilex_piper_gpio_controller (native hardware control)
    # - pose_to_gpio_converter (PoseStamped → InterfaceValue conversion)
    # - agilex_piper_gripper_action_controller (optional)
    # - foxglove bridge for web visualization

    # Robot description - choose based on gripper/probe configuration
    if include_probe_tool_value.lower() == "true":
        robot_description_xacro = os.path.join(
            agilex_piper_pkg_share, "urdf", "agilex_piper_arm_wi_probe.urdf.xacro"
        )
    else:
        robot_description_xacro = os.path.join(
            agilex_piper_pkg_share, "urdf", "agilex_piper_arm.urdf.xacro"
        )

    # Process XACRO file with parameters (native Cartesian control uses hardware Cartesian mode)
    robot_description_raw = xacro.process_file(
        robot_description_xacro,
        mappings={
            "can_interface": can_interface_value,
            "use_mock_hardware": "false",
            "motion_mode": "0",  # Cartesian mode for native hardware control
            "speed": speed_value,
        },
    ).toxml()
    robot_description = {"robot_description": robot_description_raw}

    # Controller configurations
    controller_config = os.path.join(
        agilex_piper_pkg_share, "config", "controller_manager.yaml"
    )
    gripper_config = os.path.join(
        agilex_piper_pkg_share,
        "config",
        "agilex_piper_gripper_position_controller.yaml",
    )
    gpio_config = os.path.join(
        agilex_piper_pkg_share, "config", "agilex_piper_gpio_controller.yaml"
    )

    # Foxglove bridge launch file
    foxglove_bridge_launch = os.path.join(
        get_package_share_directory("foxglove_bridge"),
        "launch",
        "foxglove_bridge_launch.xml",
    )

    # Agilex Piper Arm nodes
    agilex_piper_nodes: List[Node] = [
        # Controller manager - only loads basic controllers, no motion controllers
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            name="controller_manager",
            output="screen",
            parameters=[
                robot_description,
                controller_config,
                gripper_config if include_gripper_value.lower() == "true" else {},
                gpio_config,
            ],
            remappings=[
                ("/controller_manager/robot_description", "/robot_description"),
            ],
        ),
        # Robot state publisher
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[robot_description],
        ),
        # Joint state broadcaster (always start for state publishing)
        Node(
            package="controller_manager",
            executable="spawner",
            name="joint_state_broadcaster_spawner",
            output="screen",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager",
                "/controller_manager",
            ],
        ),
        # GPIO controller for native Cartesian control interface
        Node(
            package="controller_manager",
            executable="spawner",
            name="gpio_controller_spawner",
            output="screen",
            arguments=[
                "agilex_piper_gpio_controller",
                "--controller-manager",
                "/controller_manager",
            ],
        ),
        # Pose link projector for TCP to tool0 transformation (forward - when gripper/probe is enabled)
        (
            Node(
                package="agilex_piper_utils",
                executable="pose_link_projector",
                name="tcp_to_tool0_projector",
                output="screen",
                parameters=[
                    {"base_frame": "base_link"},
                    {"source_link": "tcp"},  # TCP link
                    {"target_link": "tool0"},  # Tool0 link
                ],
                remappings=[
                    ("~/in/pose", "/agilex_piper_gpio_controller/target_pose"),
                    (
                        "~/out/pose",
                        "/tool0_target_pose",
                    ),  # Feeds pose_to_gpio_converter
                ],
            )
            if (include_gripper_value.lower() == "true")
            or (include_probe_tool_value.lower() == "true")
            else None
        ),
        # Pose link projector for tool0 to TCP transformation (feedback)
        Node(
            package="agilex_piper_utils",
            executable="pose_link_projector",
            name="tool0_to_tcp_projector",
            output="screen",
            parameters=[
                {"base_frame": "base_link"},
                {"source_link": "tool0"},
                {
                    "target_link": (
                        "tcp"
                        if (include_gripper_value.lower() == "true")
                        or (include_probe_tool_value.lower() == "true")
                        else "tool0"
                    )
                },
                {"interface_group": "arm_current_pose"},
            ],
            remappings=[
                ("~/in/gpio_states", "/agilex_piper_gpio_controller/gpio_states"),
                ("~/out/pose", "/agilex_piper_gpio_controller/current_pose"),
            ],
        ),
        # Pose to GPIO converter for easy Cartesian control
        Node(
            package="agilex_piper_utils",
            executable="pose_to_gpio_converter",
            name="pose_to_gpio_converter",
            output="screen",
            remappings=[
                (
                    "target_pose",
                    (
                        "/agilex_piper_gpio_controller/target_pose"
                        if (include_gripper_value.lower() != "true")
                        and (include_probe_tool_value.lower() != "true")
                        else "/tool0_target_pose"
                    ),
                ),
                ("gpio_commands", "/agilex_piper_gpio_controller/commands"),
            ],
        ),
        # Foxglove bridge for web-based visualization
        IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(foxglove_bridge_launch)
        ),
    ]

    # Filter out None values from conditional nodes
    agilex_piper_nodes = [node for node in agilex_piper_nodes if node is not None]

    # Add gripper controller if requested
    if include_gripper_value.lower() == "true":
        agilex_piper_nodes.extend(
            [
                Node(
                    package="controller_manager",
                    executable="spawner",
                    name="gripper_controller_spawner",
                    output="screen",
                    arguments=[
                        "agilex_piper_gripper_position_controller",
                        "--controller-manager",
                        "/controller_manager",
                    ],
                ),
                Node(
                    package="agilex_piper_utils",
                    executable="gripper_action_adapter",
                    name="gripper_action_adapter",
                    output="screen",
                    parameters=[
                        {
                            "action_server_name": "gripper_cmd",
                            "gripper_command_topic": "gripper_command",
                            "position_controller_topic": "/agilex_piper_gripper_position_controller/commands",
                            "max_gripper_width": 0.07,
                        }
                    ],
                ),
            ]
        )

    # =========================================================================
    # 2. RealSense Camera Launch
    # =========================================================================
    # This provides:
    # - RealSense camera driver (rs_launch.py)
    # - RealSense description / URDF model
    #
    # Purpose:
    # - Provide camera streams and depth data
    # - Publish TF and joint_state for the RealSense sensor
    # - Load default hand-eye calibration configuration
    # Scoped so this launch file's own arguments (camera_mode, stream_*, speed, ...) are
    # not forwarded into rs_launch.py, which warns about every launch configuration it
    # does not recognise.
    realsense_camera_launch = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(realsense_camera_pkg_share, "launch", "rs_launch.py")
                ),
                launch_arguments={
                    "config_file": realsense_config,
                }.items(),
            )
        ],
        scoped=True,
        forwarding=False,
    )

    realsense_xacro_path = os.path.join(pkg_share, "urdf/custom_d435_camera.urdf.xacro")
    # Process xacro to URDF string using .toxml()
    realsense_urdf = xacro.process_file(
        realsense_xacro_path,
        mappings={
            "use_nominal_extrinsics": "true",
            "add_plug": "true",
            "use_mesh": "true",
            "camera_xyz": "0 0 0",
            "camera_rpy": "0 0 0",
            "connect_link": "camera_base_link",
        },
    ).toxml()

    realsense_description_node = Node(
        name="realsense_description_node",
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="camera",
        output="screen",
        parameters=[{"robot_description": realsense_urdf}],
    )

    # =========================================================================
    # 3. ChArUco Detector Launch
    # =========================================================================
    # This launch file runs the ChArUco board detector used for:
    # - Marker-based camera pose estimation
    # - Detecting ChArUco corners and IDs from camera images
    # - Publishing detection pose and transforms to ROS topics
    charuco_detector_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                charuco_detector_pkg_share, "launch", "charuco_detector.launch.py"
            )
        )
    )

    # Stream the color image to Foxglove Studio as H.264 CompressedVideo.
    #
    # This replaces the on-device OpenCV visualization window: image_to_gst_node
    # subscribes to the raw color image, encodes it with the software x264
    # encoder, and republishes it as foxglove_msgs/msg/CompressedVideo. Foxglove
    # reads that topic over foxglove_bridge (run separately), which is far
    # cheaper to transport than the raw image topic.
    stream_image_topic = context.perform_substitution(
        LaunchConfiguration("stream_image_topic")
    )
    stream_compressed_topic = context.perform_substitution(
        LaunchConfiguration("stream_compressed_topic")
    )
    stream_framerate = context.perform_substitution(
        LaunchConfiguration("stream_framerate")
    )
    stream_bitrate = context.perform_substitution(LaunchConfiguration("stream_bitrate"))
    stream_keyframe_interval = context.perform_substitution(
        LaunchConfiguration("stream_keyframe_interval")
    )

    # GStreamer elements appended after the node-owned `appsrc name=ros_image_src`.
    # The h264parse + byte-stream/au caps are required for Foxglove CompressedVideo,
    # and the trailing `appsink name=compressed_video_sink` is where the node pulls
    # encoded access units to publish.
    foxglove_stream_pipeline = " ".join(
        [
            "queue leaky=downstream max-size-buffers=2 !",
            "videoconvert !",
            "video/x-raw,format=I420 !",
            f"x264enc tune=zerolatency speed-preset=ultrafast bitrate={stream_bitrate}"
            f" key-int-max={stream_keyframe_interval} !",
            "video/x-h264,profile=(string)baseline !",
            "h264parse config-interval=-1 !",
            "video/x-h264,stream-format=byte-stream,alignment=au !",
            "appsink name=compressed_video_sink sync=false emit-signals=false"
            " max-buffers=2 drop=true",
        ]
    )

    foxglove_stream_node = Node(
        package="ros_gst_image_bridge",
        executable="image_to_gst_node",
        name="color_image_to_foxglove",
        parameters=[
            {
                "image_topic": stream_image_topic,
                # Empty derives <image_topic>/compressed_video.
                "compressed_video_topic": stream_compressed_topic,
                "gst_pipeline": foxglove_stream_pipeline,
                "framerate": stream_framerate,
                "publish_compressed_video": True,
                "compressed_video_format": "h264",
                # best_effort subscriber stays compatible with the RealSense
                # publisher regardless of its reliability setting.
                "qos_reliability": "best_effort",
                "qos_depth": 1,
                "max_buffers": 2,
                "leaky_type": "downstream",
                "block": False,
                "buffer_allocator": "system",
                # Carry the camera header stamp through so the video lines up with
                # detection topics on the Foxglove timeline.
                "use_ros_timestamps": True,
                "frame_id": "camera_color_optical_frame",
            }
        ],
        output="screen",
    )

    # Combine all nodes and launch descriptions
    return agilex_piper_nodes + [
        realsense_camera_launch,
        realsense_description_node,
        charuco_detector_launch,
        foxglove_stream_node,
    ]


def generate_launch_description() -> LaunchDescription:
    """Generate launch description for Agilex Piper Arm with teleop twist native cartesian control."""

    # Declare launch arguments
    can_interface_arg = DeclareLaunchArgument(
        "can_interface",
        default_value="can2",
        description="CAN interface for hardware communication",
    )
    include_probe_tool_arg = DeclareLaunchArgument(
        "include_probe_tool",
        default_value="false",
        description="Include probe tool attached to the robot (true/false)",
    )
    include_gripper_arg = DeclareLaunchArgument(
        "include_gripper",
        default_value="false",
        description="Include gripper controller and interfaces (true/false)",
    )
    speed_arg = DeclareLaunchArgument(
        "speed", default_value="50", description="Speed percentage (1-100, default: 50)"
    )
    camera_mode_arg = DeclareLaunchArgument(
        "camera_mode",
        default_value="eye_to_hand",
        description="Camera mode to select calibration file (empty = none)",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "stream_image_topic",
                default_value="/camera/camera/color/image_raw_charuco_detection",
                description="Raw color image topic compressed for Foxglove streaming.",
            ),
            DeclareLaunchArgument(
                "stream_compressed_topic",
                default_value="",
                description=(
                    "foxglove_msgs/CompressedVideo output topic. Empty derives "
                    "<stream_image_topic>/compressed_video."
                ),
            ),
            DeclareLaunchArgument(
                "stream_framerate",
                default_value="15/1",
                description="appsrc framerate (num/den); match the RealSense color FPS.",
            ),
            DeclareLaunchArgument(
                "stream_bitrate",
                default_value="4000",
                description="x264enc target bitrate in kbps.",
            ),
            DeclareLaunchArgument(
                "stream_keyframe_interval",
                default_value="6",
                description=(
                    "x264enc key-int-max in frames; lower gives a faster Foxglove "
                    "join at the cost of bitrate."
                ),
            ),
            # Launch arguments
            can_interface_arg,
            include_gripper_arg,
            include_probe_tool_arg,
            speed_arg,
            camera_mode_arg,
            # Use OpaqueFunction to evaluate launch configurations at runtime
            OpaqueFunction(function=launch_setup),
        ]
    )
