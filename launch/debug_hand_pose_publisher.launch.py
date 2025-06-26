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
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import FrontendLaunchDescriptionSource

def generate_launch_description():
    """
    Debug launch for hand landmark pose publisher with gesture control visualization.
    Pipeline: camera → hand landmark estimation → hand pose publisher + gesture actions → visualization

    Topic flow:
    - Camera publishes: /image_raw
    - Hand landmark estimation subscribes to: /image_raw
      and publishes: /hand_landmark_estimation/bounding_box, /hand_landmark_estimation/hand_landmarks
    - Hand pose publisher subscribes to: /hand_landmark_estimation/hand_landmarks
      and publishes: /target_pose, sends gesture actions via /execute_gesture
    - Gesture action server handles gesture execution and publishes: /hand/joint_states
    - Virtual hand visualization for debugging gesture control
    """

    # Create LaunchConfiguration objects for customizable parameters
    video_device = LaunchConfiguration('video_device', default='/dev/video0')
    landmark_model_type = LaunchConfiguration('landmark_model_type', default='mediapipe_hand_landmark')

    # Define parameter declarations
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

    # Define package directories
    foxglove_keypoint_pkg_dir = get_package_share_directory('foxglove_keypoint_publisher')
    inspire_pkg_dir = get_package_share_directory('inspire_rh56_urdf')
    inspire_rh56_pkg_dir = get_package_share_directory('inspire_rh56_dexhand')

    # Set TVM_NUM_THREADS environment variable for hand landmark estimation
    set_tvm_threads = SetEnvironmentVariable('TVM_NUM_THREADS', '2')

    # 1. Camera node
    # PUBLISHES: /image_raw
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
    # SUBSCRIBES: /image_raw
    # PUBLISHES: /hand_landmark_estimation/bounding_box, /hand_landmark_estimation/hand_landmarks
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

    # 3. Hand landmark pose publisher (DEBUG TARGET)
    # SUBSCRIBES: /hand_landmark_estimation/hand_landmarks
    # PUBLISHES: /target_pose
    # SENDS ACTIONS: /execute_gesture (three_finger_grasp)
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
            'initial_pose_x': 0.3,
            'initial_pose_y': 0.0,
            'initial_pose_z': 0.2,
            'initial_pose_roll': 3.14159,  # 180 degrees in radians
            'initial_pose_pitch': 0.0,
            'initial_pose_yaw': 3.14159,  # 180 degrees in radians
            'max_pose_x': 0.5,
            'max_pose_y': 0.4,
            'max_pose_z': 0.4,
            'min_pose_x': 0.1,
            'min_pose_y': -0.3,
            'min_pose_z': 0.1
        }],
        remappings=[
            ('/hand_landmarks', '/hand_landmark_estimation/hand_landmarks'),
            ('/target_pose', '/arm/target_pose')
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', 'INFO']
    )

    # 4. Hand gesture interpreter for gesture action processing
    # SUBSCRIBES: /execute_gesture (action server)
    # PUBLISHES: /hand/joint_states
    hand_config_path = os.path.join(inspire_rh56_pkg_dir, 'config/inspire_rh56.yaml')
    hand_interpreter_node = Node(
        package='arm_hand_control',
        executable='hand_gesture_interpreter',
        name='hand_gesture_interpreter',
        output='screen',
        parameters=[{
            'config_file': hand_config_path,
            'auto_demo_enabled': False,
        }],
        remappings=[
            ('/joint_states', '/hand/joint_states')
        ]
    )

    # 4.1 Real hand control - Inspire RH56 DexHand
    # SUBSCRIBES: /hand/joint_states (implicitly through the node)
    # CONTROLS: Physical Inspire RH56 hand connected via serial
    inspire_rh56_node = Node(
        package='inspire_rh56_dexhand',
        executable='inspire_rh56_dexhand',
        name='inspire_rh56_dexhand_node',
        parameters=[
            {'config_file': hand_config_path,
             'serial_port': '/dev/ttyUSB0',
             'command_threshold': 0}
        ],
        remappings=[
            ('/joint_states', '/hand/joint_states')
        ],
        output='screen'
    )

    # 5. Virtual hand visualization for debugging gesture control
    # 5.1 Right hand URDF publisher
    # SUBSCRIBES: /hand/joint_states
    # PUBLISHES: /tf, /tf_static (for right hand visualization)
    right_hand_urdf = os.path.join(inspire_pkg_dir, 'urdf', 'inspire_hand_right.urdf')
    with open(right_hand_urdf, 'r') as file:
        right_hand_description = file.read()

    right_hand_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='right_hand_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': right_hand_description},
            {'frame_prefix': 'right_hand/'}
        ],
        remappings=[
            ('/robot_description', '/right_hand/robot_description'),
            ('/joint_states', '/hand/joint_states')
        ]
    )

    # 5.2 Left hand URDF publisher
    # SUBSCRIBES: /hand/joint_states
    # PUBLISHES: /tf, /tf_static (for left hand visualization)
    left_hand_urdf = os.path.join(inspire_pkg_dir, 'urdf', 'inspire_hand_left.urdf')
    with open(left_hand_urdf, 'r') as file:
        left_hand_description = file.read()

    left_hand_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='left_hand_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': left_hand_description},
            {'frame_prefix': 'left_hand/'}
        ],
        remappings=[
            ('/robot_description', '/left_hand/robot_description'),
            ('/joint_states', '/hand/joint_states')
        ]
    )

    # 5.3 Create reference frames for both hands
    world_frame_publisher_right = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_frame_publisher_right',
        arguments=['0', '0', '0', '0', '0', '0', '1', 'camera', 'right_hand/base']
    )

    world_frame_publisher_left = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_frame_publisher_left',
        arguments=['0', '0', '0', '0', '0', '0', '1', 'camera', 'left_hand/base']
    )

    # 6. Target pose visualization for debugging
    # 6.1 Pose visualization node to show target end effector pose
    pose_visualization_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='target_pose_frame_publisher',
        arguments=['0', '0', '0', '0', '0', '0', '1', 'base_link', 'target_pose_frame']
    )

    # 7. Visualization nodes for debugging landmarks
    # 7.1 Bounding box visualization
    # SUBSCRIBES: /hand_landmark_estimation/bounding_box
    # PUBLISHES: /bbox_visualization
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

    # 7.2 Hand landmarks visualization
    # SUBSCRIBES: /hand_landmark_estimation/hand_landmarks
    # PUBLISHES: /landmarks_visualization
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

    # 8. Foxglove bridge for visualization in Foxglove Studio
    # BRIDGES: All relevant topics for visualization in Foxglove Studio
    foxglove_bridge_launch = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(
            os.path.join(get_package_share_directory('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml')
        )
    )

    # Return all nodes in execution order with proper grouping
    return LaunchDescription([
        # 1. Launch Arguments - Parameter configuration
        video_device_arg,                     # Camera device configuration
        landmark_model_type_arg,              # Hand landmark model selection

        # 2. Environment configuration
        set_tvm_threads,                      # Set TVM_NUM_THREADS environment variable

        # 3. Core pipeline nodes - in processing order
        camera_node,                          # Image source
        hand_landmark_estimation_node,        # Hand detection and landmark estimation
        hand_pose_publisher_node,             # DEBUG TARGET: Hand pose + gesture publisher
        hand_interpreter_node,                # Gesture action server
        inspire_rh56_node,                    # Physical hand control

        # 4. Virtual hand visualization for gesture debugging
        right_hand_publisher,                 # Right hand URDF visualization
        left_hand_publisher,                  # Left hand URDF visualization
        world_frame_publisher_right,          # Right hand reference frame
        world_frame_publisher_left,           # Left hand reference frame

        # 5. Target pose visualization
        pose_visualization_node,              # Target pose frame for debugging

        # 6. Landmark visualization nodes for debugging
        foxglove_hand_bbox_publisher_node,    # Bounding box visualization
        foxglove_hand_landmark_publisher_node, # Hand landmarks visualization

        # 7. Visualization tools
        foxglove_bridge_launch,               # Visualization bridge
    ])
