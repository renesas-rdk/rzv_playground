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
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import FrontendLaunchDescriptionSource
import xacro

def generate_launch_description():
    """
    Hand pose-controlled arm and hand launch file using direct pose commands.
    Pipeline: camera → hand landmark estimation → hand pose publisher → arm controller → physical hardware

    Topic flow:
    - Camera publishes: /image_raw
    - Hand landmark estimation subscribes to: /image_raw
      and publishes: /hand_landmark_estimation/bounding_box, /hand_landmark_estimation/hand_landmarks
    - Hand pose publisher subscribes to: /hand_landmark_estimation/hand_landmarks
      and publishes: /arm/pose_command, and /gripper_command
    - Arm controller subscribes to: /arm/pose_command and /gripper_command
      and publishes: /arm/joint_states, /arm/current_pose, /arm/status
    - Hand gesture interpreter subscribes to: /gripper_command
      and publishes: /hand/joint_states for hand control
    - Physical hand controller subscribes to: /hand/joint_states
    """

    # Launch Configuration objects
    video_device = LaunchConfiguration('video_device')
    can_interface = LaunchConfiguration('can_interface')
    end_effector_type = LaunchConfiguration('end_effector_type')

    # Parameters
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

    declare_end_effector_type = DeclareLaunchArgument(
        'end_effector_type',
        default_value='piper_gripper',
        description='Type of end effector: inspire_rh56_hand or piper_gripper',
        choices=['inspire_rh56_hand', 'piper_gripper']
    )

    # Package directories
    foxglove_keypoint_pkg_dir = get_package_share_directory('foxglove_keypoint_publisher')
    agilex_piper_pkg_dir = get_package_share_directory('agilex_piper_urdf')
    inspire_rh56_pkg_dir = get_package_share_directory('inspire_rh56_dexhand')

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

    # 3. Hand landmark pose publisher - Convert hand landmarks to target poses + gesture actions
    # Configure parameters based on end effector type
    def get_pose_params(context):
        effector = context.launch_configurations['end_effector_type']
        if effector == 'inspire_rh56_hand':
            return {
                'smoothing_factor': 0.8,
                'position_scale': 1.0,
                'dead_zone_threshold': 0.01,
                'camera_width': 640.0,
                'camera_height': 480.0,
                'target_frame': 'base_link',
                'initial_pose_x': 0.25,
                'initial_pose_y': 0.00,
                'initial_pose_z': 0.26,
                'initial_pose_roll': 3.14159,  # 180 degrees
                'initial_pose_pitch': 0.7854,  # 45 degrees
                'initial_pose_yaw': 3.14159,   # 180 degrees
                'max_pose_x': 0.40,
                'max_pose_y': 0.30,
                'max_pose_z': 0.35,
                'min_pose_x': 0.10,
                'min_pose_y': -0.10,
                'min_pose_z': 0.15,
                'max_gripper_position': 0.04, # in meters
                'min_gripper_position': 0.0,  # in meters
                'max_gripper_effort': 1.0,    # in Newtons
                'gripper_command_threshold': 0.05
            }
        else:  # piper_gripper
            return {
                'smoothing_factor': 0.8,
                'position_scale': 1.0,
                'dead_zone_threshold': 0.01,
                'camera_width': 640.0,
                'camera_height': 480.0,
                'target_frame': 'base_link',
                'initial_pose_x': 0.25,
                'initial_pose_y': 0.00,
                'initial_pose_z': 0.20,
                'initial_pose_roll': 3.14159,  # 180 degrees
                'initial_pose_pitch': 0.0,     # 0 degrees
                'initial_pose_yaw': 3.14159,   # 180 degrees
                'max_pose_x': 0.40,
                'max_pose_y': 0.30,
                'max_pose_z': 0.30,
                'min_pose_x': 0.10,
                'min_pose_y': -0.10,
                'min_pose_z': 0.10,
                'max_gripper_position': 0.04, # in meters
                'min_gripper_position': 0.0,  # in meters
                'max_gripper_effort': 1.0,    # in Newtons
                'gripper_command_threshold': 0.05
            }

    hand_pose_publisher_node = OpaqueFunction(
        function=lambda context: [Node(
            package='arm_hand_control',
            executable='hand_landmark_pose_publisher',
            name='hand_landmark_pose_publisher',
            parameters=[get_pose_params(context)],
            remappings=[
                ('/hand_landmarks', '/hand_landmark_estimation/hand_landmarks'),
                ('/target_pose', '/arm/pose_command'),
                ('/gripper_command', '/arm/gripper_command'),
            ],
            output='screen',
            arguments=['--ros-args', '--log-level', 'INFO']
        )]
    )

    # 4. Arm controller - Handle target pose commands
    arm_node = Node(
        package='agilex_piper_arm',
        executable='agilex_piper_arm_node',
        name='agilex_piper_arm_node',
        output='screen',
        parameters=[{
            'config_file': os.path.join(
                get_package_share_directory('agilex_piper_arm'), 'config/agilex_piper.yaml'),
            'can_interface': can_interface,
            'arm_enabled': True,
            'motion_mode': 0,  # Cartesian mode for pose control
            'listen_only': False
        }],
        remappings=[
            ('piper/pose_command', '/arm/pose_command'),
            ('piper/gripper_command', '/arm/gripper_command'),
            ('piper/joint_states', '/arm/joint_states'),
            ('piper/current_pose', '/arm/current_pose'),
            ('piper/status', '/arm/status')
        ]
    )

    # 5. Hand gesture interpreter - Handle gesture actions
    hand_interpreter_node = Node(
        package='arm_hand_control',
        executable='hand_gesture_interpreter',
        name='hand_gesture_interpreter',
        output='screen',
        parameters=[{
            'config_file': os.path.join(inspire_rh56_pkg_dir, 'config/inspire_rh56.yaml'),
            'auto_demo_enabled': False,
            'gripper_max_range': 0.04 # in meters
        }],
        remappings=[
            ('/joint_states', '/hand/joint_states'),
            ('/gripper_command', '/arm/gripper_command')
        ]
    )

    # 6. Physical hand controller - Inspire RH56 DexHand
    inspire_rh56_node = Node(
        package='inspire_rh56_dexhand',
        executable='inspire_rh56_dexhand',
        name='inspire_rh56_dexhand_node',
        parameters=[{
            'config_file': os.path.join(inspire_rh56_pkg_dir, 'config/inspire_rh56.yaml'),
            'serial_port': '/dev/ttyUSB0',
            'command_threshold': 0
        }],
        remappings=[
            ('/joint_states', '/hand/joint_states')
        ],
        output='screen'
    )

    # 7. URDF state publisher for arm visualization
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

    # 8. Visualization nodes for debugging hand landmarks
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

    # 9. Foxglove bridge for visualization
    foxglove_bridge_launch = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(
            os.path.join(get_package_share_directory('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml')
        )
    )

    return LaunchDescription([
        # Launch arguments
        video_device_arg,
        declare_can_interface,
        declare_end_effector_type,

        # Environment setup
        set_tvm_threads,

        # Core pipeline nodes
        camera_node,                          # Image source
        hand_landmark_estimation_node,        # Hand detection and landmark estimation
        hand_pose_publisher_node,             # Hand → pose + gesture conversion
        arm_node,                             # Arm controller (pose mode)
        hand_interpreter_node,                # Hand gesture action server
        inspire_rh56_node,                    # Physical hand controller
        robot_state_publisher,                # Arm visualization

        # Debugging visualization
        foxglove_hand_landmark_publisher_node, # Hand landmarks visualization
        foxglove_bridge_launch,               # Visualization bridge
    ])