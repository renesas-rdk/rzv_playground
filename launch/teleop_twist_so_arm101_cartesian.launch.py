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
Launch file for SO ARM101 with teleop twist cartesian control.

This launch file combines:
- Teleop twist controller for cartesian pose control via keyboard/gamepad input
- SO ARM101 cartesian motion control launch file (as sub-launch)

Pipeline: teleop controller → so_arm101_cartesian_motion_controller → hardware interface

Topic flow:
- Teleop controller subscribes to: /arm/pose/cmd_vel (geometry_msgs/msg/Twist), /current_pose
  and publishes directly to: /so_arm101_cartesian_motion_controller/target_frame (geometry_msgs/msg/PoseStamped)
- Cartesian motion controller executes pose commands on SO ARM101 hardware
- Foxglove bridge provides web-based visualization

Usage:
  # For physical robot with serial interface:
  ros2 launch rzv_playground teleop_twist_so_arm101_cartesian.launch.py
  ros2 launch rzv_playground teleop_twist_so_arm101_cartesian.launch.py serial_port:=/dev/ttyUSB1

  # For SIMULATION/TESTING without physical robot (RECOMMENDED for testing):
  ros2 launch rzv_playground teleop_twist_so_arm101_cartesian.launch.py use_mock_hardware:=true

  Then connect Foxglove Studio to ws://<foxglove_bridge_ip>:8765

  For optimal Foxglove visualization, import the configuration file:
  config/foxglove/so_arm101.json (contains pre-configured panels and layouts)

Test cartesian movement from Foxglove Teleop panel

Twist to Cartesian Mapping (based on teleop_twist_controller implementation):
  - Linear X: Forward/backward movement of end effector
  - Linear Y: Left/right movement of end effector
  - Linear Z: Up/down movement of end effector
  - Angular X: Roll rotation around X axis
  - Angular Y: Pitch rotation around Y axis
  - Angular Z: Yaw rotation around Z axis

Control gripper separately:
  # Use position command interface:
  ros2 topic pub --once /so_arm101_gripper_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.5]}"

NOTE: Use 'use_mock_hardware:=true' for simulation or safe testing without physical hardware!
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description() -> LaunchDescription:
    """Generate launch description for SO ARM101 with teleop twist cartesian control."""

    # Declare launch arguments (exposing SO ARM101 sub-launch parameters)
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyACM0',
        description='Serial port for hardware communication'
    )

    use_mock_hardware_arg = DeclareLaunchArgument(
        'use_mock_hardware',
        default_value='false',
        description='Use mock hardware for testing (true/false)'
    )

    calibration_file_arg = DeclareLaunchArgument(
        'calibration_file',
        default_value='',
        description='Path to joint calibration file (optional)'
    )

    # Get launch configurations
    serial_port = LaunchConfiguration('serial_port')
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    calibration_file = LaunchConfiguration('calibration_file')

    # Get package directories
    so_arm101_pkg_share = get_package_share_directory('so_arm101_bringup')

    # 1. Include SO ARM101 cartesian motion control launch file
    # This provides the complete robot control stack including:
    # - ros2_control_node with hardware interface
    # - robot_state_publisher for URDF/TF
    # - joint_state_broadcaster
    # - so_arm101_cartesian_motion_controller
    # - so_arm101_gripper_position_controller
    # - foxglove_bridge for visualization
    so_arm101_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(so_arm101_pkg_share, 'launch', 'so_arm101_cartesian_motion_control.launch.py')
        ),
        launch_arguments={
            'serial_port': serial_port,
            'use_mock_hardware': use_mock_hardware,
            'calibration_file': calibration_file,
        }.items()
    )

    # 2. Teleop twist controller node for cartesian pose control
    # SUBSCRIBES: /arm/pose/cmd_vel (geometry_msgs/msg/Twist for cartesian velocity commands)
    #             /current_pose (geometry_msgs/msg/PoseStamped for feedback)
    # PUBLISHES: /so_arm101_cartesian_motion_controller/target_frame (geometry_msgs/msg/PoseStamped)
    teleop_node = Node(
        package='arm_hand_control',
        executable='teleop_twist_controller',
        name='teleop_twist_controller',
        output='screen',
        parameters=[{
            'linear_scale': 0.01,
            'angular_scale': 0.05,
            'joint_names': ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
        }],
        remappings=[
            # Input topics
            ('pose/cmd_vel', '/arm/pose/cmd_vel'),
            ('current_pose', '/so_arm101_cartesian_motion_controller/current_pose'),

            # Output topics
            ('pose_command', '/so_arm101_cartesian_motion_controller/target_frame'),
        ]
    )

    # Return launch description with all components
    return LaunchDescription([
        # Launch arguments
        serial_port_arg,
        use_mock_hardware_arg,
        calibration_file_arg,

        # Launch components
        so_arm101_control_launch,  # Complete SO ARM101 control stack
        teleop_node,               # Teleop twist controller for cartesian control
    ])