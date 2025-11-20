# Copyright 2023 Intel Corporation. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource


import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description() -> LaunchDescription:
    """Generate launch description for Agilex Piper Arm with teleop twist native cartesian control."""

    # Declare launch arguments (exposing Agilex Piper Arm sub-launch parameters)
    can_interface_arg = DeclareLaunchArgument(
        'can_interface',
        default_value='can2',
        description='CAN interface for hardware communication'
    )

    include_probe_tool_arg = DeclareLaunchArgument(
        'include_probe_tool',
        default_value='false',
        description='CAN interface for hardware communication'
    )

    include_gripper_arg = DeclareLaunchArgument(
        'include_gripper',
        default_value='false',
        description='Include gripper controller and interfaces (true/false)'
    )

    # Get launch configurations
    can_interface = LaunchConfiguration('can_interface')
    include_gripper = LaunchConfiguration('include_gripper')
    include_probe_tool = LaunchConfiguration('include_probe_tool')


    # Get package directories
    agilex_piper_pkg_share = get_package_share_directory('agilex_piper_arm_bringup')
    realsense_camera_pkg_share = get_package_share_directory('realsense2_camera')
    realsense_description_pkg_share = get_package_share_directory('realsense2_description')
    charuco_detector_pkg_share = get_package_share_directory('charuco_detector')
    pkg_share = get_package_share_directory('rzv_playground')

    # Load config for realsense camera
    realsense_config = os.path.join(
        pkg_share,
        'config',
        'handeyecalibration',
        'realsense_handeye_config.yaml'
    )

    # 1. Include Agilex Piper Arm native cartesian control launch file
    # This provides the complete robot control stack including:
    # - ros2_control_node with hardware interface (native Cartesian mode)
    # - robot_state_publisher for URDF/TF
    # - joint_state_broadcaster
    # - agilex_piper_gpio_controller (native hardware control)
    # - pose_to_gpio_converter (PoseStamped → InterfaceValue conversion)
    # - agilex_piper_gripper_action_controller (optional)
    # - foxglove_bridge for visualization
    agilex_piper_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(agilex_piper_pkg_share, 'launch', 'agilex_piper_native_cartesian_control.launch.py')
        ),
        launch_arguments={
            'can_interface': can_interface,
            'include_gripper': include_gripper,
            'include_probe_tool': include_probe_tool,
        }.items()
    )
    # 2. Include RealSense camera launch files
    # This provides:
    # - RealSense camera driver (rs_launch.py)
    # - RealSense description / URDF model (view_model.launch.py)
    #
    # Purpose:
    # - Provide camera streams and depth data
    # - Publish TF and joint_state for the RealSense sensor
    # - Load default hand-eye calibration configuration
    realsense_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(realsense_camera_pkg_share, 'launch', 'rs_launch.py')
        ),
        launch_arguments={
            'config_file': realsense_config,
        }.items()
    )

    realsense_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(realsense_description_pkg_share, 'launch', 'view_model.launch.py')
        ),
        launch_arguments={
            'use_rviz': 'False',
            'model' : 'custom_d435_camera.urdf.xacro'
        }.items()
    )

    # 3. Include ChArUco detector launch file
    #
    # This launch file runs the ChArUco board detector used for:
    # - Marker-based camera pose estimation
    # - Detecting ChArUco corners and IDs from camera images
    # - Publishing detection pose and transforms to ROS topics
    #
    # It subscribes to the RealSense image topics and outputs the detected
    # ChArUco markers, corner positions, and optional pose estimates.
    #
    # NOTE:
    #   Make sure to verify the YAML configuration file for this node—
    #   especially the input topics and ChArUco board parameters—so that
    #   the detector uses the correct camera streams and board description.

    charuco_detector_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(charuco_detector_pkg_share, 'launch', 'charuco_detector.launch.py')
        )
    )

    # Return launch description with all components
    return LaunchDescription([
        # Launch arguments
        can_interface_arg,
        include_gripper_arg,
        include_probe_tool_arg,
        # Launch components
        agilex_piper_control_launch,  # Complete Agilex Piper Arm native control stack
        realsense_camera_launch,      # Realsense Camera
        realsense_description_launch,
        charuco_detector_launch,
    ])