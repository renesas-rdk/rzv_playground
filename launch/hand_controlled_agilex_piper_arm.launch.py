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

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch.launch_description_sources import FrontendLaunchDescriptionSource
import xacro

def generate_launch_description():
    """
    Combined hand-controlled arm launch file.
    Pipeline: camera → hand landmark estimation → hand twist publisher → teleop controller → arm controller → visualization

    Topic flow:
    - Camera publishes: /image_raw
    - Hand landmark estimation subscribes to: /image_raw
      and publishes: /hand_landmark_estimation/bounding_box, /hand_landmark_estimation/hand_landmarks
    - Hand twist publisher subscribes to: /hand_landmark_estimation/hand_landmarks
      and publishes: /arm/pose/cmd_vel (connected to teleop controller)
    - Teleop controller subscribes to: /arm/pose/cmd_vel, /arm/joint/cmd_vel, /arm/joint_states, /arm/current_pose
      and publishes: /arm/pose_command, /arm/joint_command
    - Arm controller subscribes to: /arm/pose_command, /arm/joint_command
      and publishes: /arm/joint_states, /arm/current_pose, /arm/status
    - URDF state publisher uses /arm/joint_states for visualization
    """

    # Launch Configuration objects
    video_device = LaunchConfiguration('video_device', default='/dev/video0')
    landmark_model_type = LaunchConfiguration('landmark_model_type', default='mediapipe_hand_landmark')
    arm_config = LaunchConfiguration('arm_config_file')
    can_interface = LaunchConfiguration('can_interface')
    arm_enabled = LaunchConfiguration('arm_enabled')
    motion_mode = LaunchConfiguration('motion_mode')
    listen_only = LaunchConfiguration('listen_only')

    # Hand detection arguments
    video_device_arg = DeclareLaunchArgument(
        'video_device',
        default_value='/dev/video0',
        description='Video device path for camera input'
    )

    landmark_model_type_arg = DeclareLaunchArgument(
        'landmark_model_type',
        default_value='mediapipe_hand_landmark',
        description='Type of hand landmark model to use'
    )

    # Arm control arguments
    arm_control_pkg_dir = get_package_share_directory('arm_hand_control')
    declare_arm_config = DeclareLaunchArgument(
        'arm_config_file',
        default_value=TextSubstitution(text=os.path.join(arm_control_pkg_dir, 'config/arm/agilex_piper.yaml')),
        description='Path to the arm configuration file'
    )

    declare_can_interface = DeclareLaunchArgument(
        'can_interface',
        default_value='can2',
        description='CAN interface to use for the arm controller'
    )

    declare_arm_enabled = DeclareLaunchArgument(
        'arm_enabled',
        default_value='true',
        description='Enable the arm on startup'
    )

    declare_control_mode = DeclareLaunchArgument(
        'motion_mode',
        default_value='0',
        description='Motion mode: 0=Cartesian (for hand control), 1=Joint'
    )

    declare_listen_only = DeclareLaunchArgument(
        'listen_only',
        default_value='false',
        description='If true, commands will be received but not executed'
    )

    # Package directories
    foxglove_keypoint_pkg_dir = get_package_share_directory('foxglove_keypoint_publisher')
    agilex_piper_pkg_dir = get_package_share_directory('agilex_piper_urdf')

    # Environment setup
    set_tvm_threads = SetEnvironmentVariable('TVM_NUM_THREADS', '2')

    # 1. Camera node - Image source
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

    # 2. Hand landmark estimation node
    hand_landmark_estimation_node = Node(
        package='rzv_pose_estimation',
        executable='hand_landmark_estimation',
        name='hand_landmark_estimation',
        parameters=[{
            'confidence_threshold': 0.5,
            'landmark_model_type': landmark_model_type,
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

    # 3. Hand landmark twist publisher - Convert hand landmarks to twist commands
    hand_twist_publisher_node = Node(
        package='arm_hand_control',
        executable='hand_landmark_twist_publisher',
        name='hand_landmark_twist_publisher',
        parameters=[{
            'smoothing_factor': 0.8,
            'position_scale': 4.0,
            'orientation_scale': 1.0,
            'dead_zone_threshold': 0.2,
            'max_twist_linear': 1.0,
            'max_twist_angular': 1.0
        }],
        remappings=[
            ('/hand_landmarks', '/hand_landmark_estimation/hand_landmarks'),
            ('/pose/cmd_vel', '/arm/pose/cmd_vel')  # Connect to teleop input
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', 'INFO']
    )

    # 4. Teleop controller - Convert twist commands to arm commands
    teleop_node = Node(
        package='arm_hand_control',
        executable='teleop_twist_controller',
        name='teleop_twist_controller',
        output='screen',
        parameters=[{
            'linear_scale': 0.01,
            'angular_scale': 0.01,
            'joint_vel_scale': 0.01
        }],
        remappings=[
            ('pose/cmd_vel', '/arm/pose/cmd_vel'),
            ('joint/cmd_vel', '/arm/joint/cmd_vel'),
            ('joint_states', '/arm/joint_states'),
            ('current_pose', '/arm/current_pose'),
            ('pose_command', '/arm/pose_command'),
            ('joint_command', '/arm/joint_command'),
        ]
    )

    # 5. Arm controller
    arm_node = Node(
        package='arm_hand_control',
        executable='agilex_piper_arm',
        name='agilex_piper_arm',
        output='screen',
        parameters=[{
            'config_file': arm_config,
            'can_interface': can_interface,
            'arm_enabled': arm_enabled,
            'motion_mode': motion_mode,
            'listen_only': listen_only
        }],
        remappings=[
            ('piper/pose_command', '/arm/pose_command'),
            ('piper/joint_command', '/arm/joint_command'),
            ('piper/joint_states', '/arm/joint_states'),
            ('piper/current_pose', '/arm/current_pose'),
            ('piper/status', '/arm/status')
        ]
    )

    # 6. URDF state publisher for arm visualization
    xacro_file = os.path.join(agilex_piper_pkg_dir, 'urdf', 'agilex_piper_arm_only.urdf.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw}],
        remappings=[
            ('/joint_states', '/arm/joint_states')
        ]
    )

    # 7. Visualization nodes for debugging hand landmarks
    bbox_config_path = os.path.join(foxglove_keypoint_pkg_dir, 'config/poses/bounding_box.yaml')
    foxglove_hand_bbox_publisher_node = Node(
        package='foxglove_keypoint_publisher',
        executable='foxglove_keypoint_publisher_node',
        name='foxglove_hand_bbox_publisher',
        parameters=[{'config_file': bbox_config_path}],
        remappings=[
            ('/keypoint_poses', '/hand_landmark_estimation/bounding_box'),
            ('/keypoint_visualization', '/bbox_visualization')
        ],
        output='screen'
    )

    landmark_config_path = os.path.join(foxglove_keypoint_pkg_dir, 'config/poses/hand_landmarks.yaml')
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

    # 8. Foxglove bridge for visualization
    foxglove_bridge_launch = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(
            os.path.join(get_package_share_directory('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml')
        )
    )

    return LaunchDescription([
        # Launch arguments
        video_device_arg,
        landmark_model_type_arg,
        declare_arm_config,
        declare_can_interface,
        declare_arm_enabled,
        declare_control_mode,
        declare_listen_only,

        # Environment setup
        set_tvm_threads,

        # Core pipeline nodes
        camera_node,                          # Image source
        hand_landmark_estimation_node,        # Hand detection
        hand_twist_publisher_node,            # Hand → twist conversion
        teleop_node,                          # Twist → arm commands
        arm_node,                             # Arm controller
        robot_state_publisher,                # Arm visualization

        # Debugging visualization
        foxglove_hand_bbox_publisher_node,    # Hand bounding box viz
        foxglove_hand_landmark_publisher_node, # Hand landmarks viz
        foxglove_bridge_launch,               # Visualization bridge
    ])
