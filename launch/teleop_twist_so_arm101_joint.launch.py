#!/usr/bin/env python3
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

"""
Launch file for SO ARM101 with teleop twist joint jogging control.

Pipeline: teleop controller → so_arm101_joint_position_controller → hardware interface

Topic flow:
- Teleop controller subscribes to: /arm/joint/cmd_vel (geometry_msgs/msg/Twist), /joint_states
  and publishes directly to: /so_arm101_joint_position_controller/commands (std_msgs/msg/Float64MultiArray)
- Joint position controller executes position commands on SO ARM101 hardware
- Foxglove bridge provides web-based visualization

Parameters:
  serial_port (string, default='/dev/ttyACM0'):
    Serial port for hardware communication (e.g., '/dev/ttyACM0', '/dev/ttyUSB0', '/dev/ttyUSB1').
    USB-to-serial adapters are typically '/dev/ttyUSB*', direct USB connections '/dev/ttyACM*'.

  use_mock_hardware (bool, default='false'):
    Enable mock hardware simulation for testing without physical robot.
    Set to 'true' for safe testing and development.

  calibration_file (string, default=''):
    Path to joint calibration file for improved accuracy (optional).
    Leave empty to use default calibration values.

Usage:
  # For physical robot with default serial interface:
  ros2 launch rzv_playground teleop_twist_so_arm101_joint.launch.py

  # For physical robot with custom serial interface:
  ros2 launch rzv_playground teleop_twist_so_arm101_joint.launch.py serial_port:=/dev/ttyUSB1

  # For physical robot with calibration file:
  ros2 launch rzv_playground teleop_twist_so_arm101_joint.launch.py calibration_file:=/path/to/calibration.yaml

  # For SIMULATION/TESTING without physical robot (RECOMMENDED for testing):
  ros2 launch rzv_playground teleop_twist_so_arm101_joint.launch.py use_mock_hardware:=true

  Then connect Foxglove Studio to ws://<foxglove_bridge_ip>:8765

  For optimal Foxglove visualization, import the configuration file:
  config/foxglove/so_arm101.json (contains pre-configured panels and layouts)

Test joint jogging with twist commands:
  # Move shoulder_pan joint (using twist angular.z):
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.2}}"

  # Move shoulder_lift joint (using twist linear.z):
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{linear: {z: -0.2}}"

  # Move elbow_flex joint (using twist linear.y):
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{linear: {y: 0.2}}"

  # Move wrist_flex joint (using twist linear.x):
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"

  # Move wrist_roll joint (using twist angular.x):
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{angular: {x: 0.3}}"

  # Move multiple joints simultaneously:
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{
    linear: {x: 0.5, y: -0.5, z: 0.5},
    angular: {x: 0.3, z: 0.3}
  }"

  # Stop all joints:
  ros2 topic pub --once /arm/joint/cmd_vel geometry_msgs/msg/Twist "{
    linear: {x: 0.0, y: 0.0, z: 0.0},
    angular: {x: 0.0, y: 0.0, z: 0.0}
  }"

or publish similar topics from Foxglove Teleop panel

Joint names for SO ARM101:
  - shoulder_pan   (Base rotation)     → Twist angular.z
  - shoulder_lift  (Shoulder)          → Twist linear.z
  - elbow_flex     (Elbow)             → Twist linear.y
  - wrist_flex     (Wrist 1)           → Twist linear.x
  - wrist_roll     (Wrist 2)           → Twist angular.x

Twist to Joint Mapping (based on teleop_twist_controller implementation):
  - Joint 1 (shoulder_pan): angular.z * joint_vel_scale
  - Joint 2 (shoulder_lift): linear.z * joint_vel_scale
  - Joint 3 (elbow_flex): linear.y * joint_vel_scale
  - Joint 4 (wrist_flex): linear.x * joint_vel_scale
  - Joint 5 (wrist_roll): angular.x * joint_vel_scale

Test gripper control:
  # Use position command interface (0.0 = closed, 1.0 = fully open):
  ros2 topic pub --once /so_arm101_gripper_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.5]}"

  # Close gripper:
  ros2 topic pub --once /so_arm101_gripper_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0]}"

  # Open gripper:
  ros2 topic pub --once /so_arm101_gripper_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0]}"

Monitoring:
  # Check current joint positions:
  ros2 topic echo /joint_states

  # Monitor joint position commands:
  ros2 topic echo /so_arm101_joint_position_controller/commands

Observe the arm moving in Foxglove Studio.

NOTE: Use 'use_mock_hardware:=true' for safe testing without physical hardware!
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description() -> LaunchDescription:
    """Generate launch description for SO ARM101 with teleop twist joint jogging."""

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

    # 1. Include SO ARM101 joint position control launch file
    # This provides the complete robot control stack including:
    # - ros2_control_node with hardware interface
    # - robot_state_publisher for URDF/TF
    # - joint_state_broadcaster
    # - so_arm101_joint_position_controller
    # - so_arm101_gripper_position_controller
    # - foxglove_bridge for visualization
    so_arm101_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(so_arm101_pkg_share, 'launch', 'so_arm101_joint_position_control.launch.py')
        ),
        launch_arguments={
            'serial_port': serial_port,
            'use_mock_hardware': use_mock_hardware,
            'calibration_file': calibration_file,
        }.items()
    )

    # 2. Teleop twist controller node for joint jogging
    # SUBSCRIBES: /arm/joint/cmd_vel (geometry_msgs/msg/Twist for joint velocity commands)
    #             /joint_states (sensor_msgs/msg/JointState for feedback)
    # PUBLISHES: /so_arm101_joint_position_controller/commands (std_msgs/msg/Float64MultiArray)
    teleop_node = Node(
        package='arm_hand_control',
        executable='teleop_twist_controller',
        name='teleop_twist_controller',
        output='screen',
        parameters=[{
            'joint_vel_scale': 0.1,
            'joint_names': ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
        }],
        remappings=[
            # Input topics
            ('joint/cmd_vel', '/arm/joint/cmd_vel'),            # Joint velocity commands
            ('joint_states', '/joint_states'),                  # Joint state feedback from hardware

            # Output topics
            ('joint_command', '/so_arm101_joint_position_controller/commands'),  # Direct to controller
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
        teleop_node,               # Teleop twist controller for joint jogging
    ])