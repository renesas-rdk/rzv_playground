#!/usr/bin/env python3
# *********************************************************************************************************************
# Copyright [2025] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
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

"""
Launch file for hand palm pose teleoperation driving the Agilex Piper Arm with gripper.

This launch file starts:
- v4l2_camera_node: Camera capture from USB/built-in camera
- hand_landmark_estimation: MediaPipe-based hand landmark detection
- hand_landmark_pose_publisher: Converts hand landmarks to arm cartesian poses and gripper commands
- teleop_twist_controller: Manual cartesian pose control via keyboard/gamepad
- foxglove_keypoint_publisher: Hand landmark visualization for Foxglove Studio
- agilex_piper_cartesian_motion_control: Complete arm control stack with ros2_control
- foxglove_bridge: WebSocket bridge for Foxglove Studio visualization

Pipeline:
- Camera stream → hand landmark estimation → hand pose publisher
- Hand pose publisher outputs cartesian target poses for the Agilex Piper cartesian motion controller
- Hand pose publisher outputs gripper commands for the Piper gripper

Parameters:
  video_device (string, default='/dev/video0'):
    Video device path for camera capture (e.g., '/dev/video0', '/dev/video1').
    USB cameras are typically '/dev/video0', built-in cameras may be '/dev/video2'.

  can_interface (string, default='can2'):
    CAN interface name for Agilex Piper arm hardware communication.
    Only relevant when use_mock_hardware=false and using cartesian motion control.

  use_mock_hardware (bool, default='false'):
    Enable mock hardware simulation for testing without physical robot.
    Set to 'true' for safe testing and development.
    Only relevant when using cartesian motion control.

  include_gripper (bool, default='true'):
    Include gripper controller and action adapter in the system.
    When enabled, provides both action (/gripper_cmd) and topic (/gripper_command) interfaces.
    Note: Only applies to 'agilex_piper_cartesian_motion_control.launch.py'.

  bringup_launch_file (string, default='agilex_piper_cartesian_motion_control.launch.py'):
    Bringup launch file to use for arm control. Options:
    - 'agilex_piper_cartesian_motion_control.launch.py': Full arm control with hardware/mock hardware
    - 'agilex_piper_mujoco_cartesian_control.launch.py': Companion nodes for MuJoCo simulation (always includes gripper)

Usage:
  # For physical robot with default CAN interface:
  ros2 launch rzv_playground hand_palm_pose_teleop_piper_gripper.launch.py

  # For physical robot with custom CAN interface:
  ros2 launch rzv_playground hand_palm_pose_teleop_piper_gripper.launch.py can_interface:=can1

  # For arm-only configuration (without gripper):
  ros2 launch rzv_playground hand_palm_pose_teleop_piper_gripper.launch.py include_gripper:=false

  # For SIMULATION/TESTING without physical robot (RECOMMENDED for testing):
  ros2 launch rzv_playground hand_palm_pose_teleop_piper_gripper.launch.py use_mock_hardware:=true

  # For MuJoCo simulation companion nodes (when MuJoCo runs on PC host):
  ros2 launch rzv_playground hand_palm_pose_teleop_piper_gripper.launch.py \
    bringup_launch_file:=agilex_piper_mujoco_cartesian_control.launch.py

  Then connect Foxglove Studio to ws://<foxglove_bridge_ip>:8765 and import the pre-configured layout.

Hand Pose Control:
  The system automatically converts hand gestures to arm poses:
  - Hand position → End effector cartesian position
  - Hand orientation → End effector orientation
  - Finger pinch gesture → Gripper open/close commands

Manual Override (when needed):
  # Manual cartesian movement:
  ros2 topic pub --rate 10 /arm/pose/cmd_vel geometry_msgs/msg/Twist "{
    linear: {x: 0.1, y: 0.1, z: 0.1},
    angular: {x: 0.05, y: 0.05, z: 0.05}
  }"

  # Manual gripper control (when include_gripper=true):
  ros2 action send_goal /gripper_cmd \
    control_msgs/action/ParallelGripperCommand "{command: {position: [0.04], effort: [10.0]}}"

  # Or use topic interface:
  ros2 topic pub /gripper_command control_msgs/msg/GripperCommand "{position: 0.04, max_effort: 10.0}"

For optimal visualization, import the Foxglove configuration:
config/foxglove/arm_ros2_control.json (contains pre-configured panels and layouts)

Observe in Foxglove Studio:
- Live camera feed with hand landmark overlays
- 3D robot model with real-time pose updates
- Hand gesture recognition and gripper control visualization

NOTE: Use 'use_mock_hardware:=true' for safe testing without physical hardware!
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Generate launch description for hand palm pose teleoperation."""

    # Launch configurations
    video_device = LaunchConfiguration('video_device')
    can_interface = LaunchConfiguration('can_interface')
    include_gripper = LaunchConfiguration('include_gripper')
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    bringup_launch_file = LaunchConfiguration('bringup_launch_file')

    # Launch arguments
    video_device_arg = DeclareLaunchArgument(
        'video_device',
        default_value='/dev/video0',
        description='Video device path for camera input'
    )

    declare_can_interface = DeclareLaunchArgument(
        'can_interface',
        default_value='can2',
        description='CAN interface to use for the arm controller'
    )

    declare_include_gripper = DeclareLaunchArgument(
        'include_gripper',
        default_value='true',
        description='Include gripper controller and interfaces (true/false)'
    )

    declare_use_mock_hardware = DeclareLaunchArgument(
        'use_mock_hardware',
        default_value='false',
        description='Use mock hardware for testing without the physical arm (true/false)'
    )

    declare_bringup_launch_file = DeclareLaunchArgument(
        'bringup_launch_file',
        default_value='agilex_piper_cartesian_motion_control.launch.py',
        description='Bringup launch file to use (agilex_piper_cartesian_motion_control.launch.py or agilex_piper_mujoco_cartesian_control.launch.py)'
    )

    # Camera (v4l2)
    camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='v4l2_camera',
        parameters=[{
            'video_device': video_device,
            'output_encoding': 'yuv422_yuy2',
            'image_size': [640, 480]
        }],
        output='screen'
    )

    # Hand landmark estimation
    hand_landmark_estimation_node = Node(
        package='rzv_pose_estimation',
        executable='hand_landmark_estimation',
        name='hand_landmark_estimation',
        parameters=[{
            'confidence_threshold': 0.5,
            'landmark_model_type': 'mediapipe_hand_landmark',
            'smoothing_enabled': True,
            'smoothing_factor': 0.6,
            'bbox_expansion_scale': 1.5,
            'bbox_size_threshold': 32,
        }],
        remappings=[
            ('/image_raw', '/image_raw'),
            ('/bounding_box', '/hand_landmark_estimation/bounding_box'),
            ('/hand_landmarks', '/hand_landmark_estimation/hand_landmarks'),
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', 'INFO']
    )

    # Hand landmark pose publisher (configured for Piper gripper)
    hand_pose_publisher_node = Node(
        package='arm_hand_control',
        executable='hand_landmark_pose_publisher',
        name='hand_landmark_pose_publisher',
        parameters=[{
            'smoothing_factor': 0.8,
            'position_scale': 1.0,
            'dead_zone_threshold': 0.01,
            'camera_width': 640.0,
            'camera_height': 480.0,
            'target_frame': 'base_link',
            'initial_pose_x': 0.25,
            'initial_pose_y': 0.00,
            'initial_pose_z': 0.20,
            'initial_pose_roll': 0.0,
            'initial_pose_pitch': 3.14159,
            'initial_pose_yaw': 3.14159 / 2.0,
            'max_pose_x': 0.40,
            'max_pose_y': 0.30,
            'max_pose_z': 0.30,
            'min_pose_x': 0.10,
            'min_pose_y': -0.30,
            'min_pose_z': 0.01,
            'max_gripper_position': 0.07,
            'min_gripper_position': 0.0,
            'max_gripper_effort': 1.0,
            'gripper_command_threshold': 0.05
        }],
        remappings=[
            ('/hand_landmarks', '/hand_landmark_estimation/hand_landmarks'),
            ('/target_pose', '/agilex_piper_cartesian_motion_controller/target_frame'),
            ('/gripper_command', '/gripper_command'),
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', 'INFO']
    )

    # Teleop twist controller for cartesian pose control via keyboard/gamepad
    # SUBSCRIBES: /arm/pose/cmd_vel (geometry_msgs/msg/Twist for cartesian velocity commands)
    #             /current_pose (geometry_msgs/msg/PoseStamped for feedback)
    # PUBLISHES: /agilex_piper_cartesian_motion_controller/target_frame (geometry_msgs/msg/PoseStamped)
    teleop_twist_controller_node = Node(
        package='arm_hand_control',
        executable='teleop_twist_controller',
        name='teleop_twist_controller',
        output='screen',
        parameters=[{
            'linear_scale': 0.01,
            'angular_scale': 0.05,
            'joint_names': ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        }],
        remappings=[
            # Input topics
            ('pose/cmd_vel', '/arm/pose/cmd_vel'),
            ('current_pose', '/agilex_piper_cartesian_motion_controller/current_pose'),
            # Output topics
            ('pose_command', '/agilex_piper_cartesian_motion_controller/target_frame'),
        ]
    )

    # Visualization of hand landmarks in Foxglove
    foxglove_keypoint_pkg_share = get_package_share_directory('foxglove_keypoint_publisher')
    landmark_config_path = os.path.join(
        foxglove_keypoint_pkg_share,
        'config',
        'poses',
        'hand_landmarks.yaml'
    )

    foxglove_hand_landmark_publisher_node = Node(
        package='foxglove_keypoint_publisher',
        executable='foxglove_keypoint_publisher_node',
        name='foxglove_hand_landmark_publisher',
        parameters=[{'config_file': landmark_config_path}],
        remappings=[
            ('/keypoint_poses', '/hand_landmark_estimation/hand_landmarks'),
            ('/keypoint_visualization', '/landmarks_visualization')
        ],
        output='screen'
    )

    def create_bringup_launch(context, *args, **kwargs):
        """Create the appropriate bringup launch based on the selected launch file."""
        bringup_launch_file_value = bringup_launch_file.perform(context)
        agilex_piper_pkg_share = get_package_share_directory('agilex_piper_arm_bringup')

        # Determine launch arguments based on the selected launch file
        if bringup_launch_file_value == 'agilex_piper_mujoco_cartesian_control.launch.py':
            # For MuJoCo launch, only pass max_gripper_width (no include_gripper parameter)
            launch_args = {}
        else:
            # For regular cartesian motion control launch
            launch_args = {
                'can_interface': can_interface,
                'use_mock_hardware': use_mock_hardware,
                'include_gripper': include_gripper,
            }

        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    agilex_piper_pkg_share,
                    'launch',
                    bringup_launch_file_value
                )
            ),
            launch_arguments=launch_args.items()
        )]

    # Include Agilex Piper Arm control stack (dynamically selected)
    agilex_piper_control_launch = OpaqueFunction(function=create_bringup_launch)

    return LaunchDescription([
        # Launch arguments
        video_device_arg,
        declare_can_interface,
        declare_use_mock_hardware,
        declare_include_gripper,
        declare_bringup_launch_file,

        # Sub-launch for robot arm bringup
        agilex_piper_control_launch,

        # Vision and pose estimation pipeline
        camera_node,
        hand_landmark_estimation_node,
        hand_pose_publisher_node,
        teleop_twist_controller_node,
        foxglove_hand_landmark_publisher_node,
    ])
