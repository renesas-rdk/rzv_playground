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
    Debug launch for hand landmark twist publisher.
    Pipeline: camera → hand landmark estimation → hand twist publisher → visualization

    Topic flow:
    - Camera publishes: /image_raw
    - Hand landmark estimation subscribes to: /image_raw
      and publishes: /hand_landmark_estimation/bounding_box, /hand_landmark_estimation/hand_landmarks
    - Hand twist publisher subscribes to: /hand_landmark_estimation/hand_landmarks
      and publishes: /pose/cmd_vel
    - Visualization nodes for debugging landmarks and twist commands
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
    arm_control_pkg_dir = get_package_share_directory('arm_hand_control')
    foxglove_keypoint_pkg_dir = get_package_share_directory('foxglove_keypoint_publisher')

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

    # 3. Hand landmark twist publisher (DEBUG TARGET)
    # SUBSCRIBES: /hand_landmark_estimation/hand_landmarks
    # PUBLISHES: /pose/cmd_vel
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
            ('/pose/cmd_vel', '/arm/pose/cmd_vel')
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', 'INFO']
    )

    # 4. Visualization nodes for debugging
    # 4.1 Bounding box visualization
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

    # 4.2 Hand landmarks visualization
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

    # 5. Foxglove bridge for visualization in Foxglove Studio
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

        # 3. Pipeline nodes - in processing order
        camera_node,                          # Image source
        hand_landmark_estimation_node,        # Hand detection and landmark
        hand_twist_publisher_node,            # DEBUG TARGET: Hand twist publisher

        # 4. Visualization nodes for debugging
        foxglove_hand_bbox_publisher_node,    # Bounding box visualization
        foxglove_hand_landmark_publisher_node, # Hand landmarks visualization

        # 5. Visualization tools
        foxglove_bridge_launch,               # Visualization bridge
    ])
