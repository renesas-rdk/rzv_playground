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
Launch file for Agilex Piper Arm with teleop twist native cartesian control.

Pipeline: teleop controller → pose converter → GPIO controller (hardware-native) → hardware interface

Topic flow:
- Teleop controller subscribes to: /arm/pose/cmd_vel (geometry_msgs/msg/Twist), /current_pose
  and publishes to: /agilex_piper_gpio_controller/target_pose (geometry_msgs/msg/PoseStamped)
- Pose converter converts PoseStamped to control_msgs/msg/InterfaceValue
- GPIO controller executes pose commands directly on Agilex Piper Arm hardware (native mode)
- Foxglove bridge provides web-based visualization

Parameters:
  can_interface (string, default='can2'):
    CAN interface name for hardware communication (e.g., 'can0', 'can1', 'can2').
    Only relevant when use_mock_hardware=false.

  include_gripper (bool, default='true'):
    Include gripper controller and action adapter in the system.
    When enabled, provides both action (/gripper_cmd) and topic (/gripper_command) interfaces.

Usage:
  # For physical robot with CAN interface:
  ros2 launch rzv_playground teleop_twist_agilex_piper_arm_native_cartesian.launch.py
  ros2 launch rzv_playground teleop_twist_agilex_piper_arm_native_cartesian.launch.py can_interface:=can1

  # For arm-only configuration (without gripper):
  ros2 launch rzv_playground teleop_twist_agilex_piper_arm_native_cartesian.launch.py include_gripper:=false

  Then connect Foxglove Studio to ws://<foxglove_bridge_ip>:8765

  For optimal Foxglove visualization, import the configuration file:
  config/foxglove/arm_ros2_control.json (contains pre-configured panels and layouts)

Test native cartesian movement with twist commands:
  # Move end effector forward/backward (X axis):
  ros2 topic pub --rate 10 /arm/pose/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"

  # Move end effector left/right (Y axis):
  ros2 topic pub --rate 10 /arm/pose/cmd_vel geometry_msgs/msg/Twist "{linear: {y: 0.1}}"

  # Move end effector up/down (Z axis):
  ros2 topic pub --rate 10 /arm/pose/cmd_vel geometry_msgs/msg/Twist "{linear: {z: 0.1}}"

  # Rotate around X axis (roll):
  ros2 topic pub --rate 10 /arm/pose/cmd_vel geometry_msgs/msg/Twist "{angular: {x: 0.1}}"

  # Rotate around Y axis (pitch):
  ros2 topic pub --rate 10 /arm/pose/cmd_vel geometry_msgs/msg/Twist "{angular: {y: 0.1}}"

  # Rotate around Z axis (yaw):
  ros2 topic pub --rate 10 /arm/pose/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.1}}"

  # Combined movement:
  ros2 topic pub --rate 10 /arm/pose/cmd_vel geometry_msgs/msg/Twist "{
    linear: {x: 0.1, y: 0.1, z: 0.1},
    angular: {x: 0.05, y: 0.05, z: 0.05}
  }"

or publish similar topics from Foxglove Teleop panel

Twist to Native Cartesian Mapping (via hardware-native implementation):
  - Linear X: Forward/backward movement of end effector (native hardware control)
  - Linear Y: Left/right movement of end effector (native hardware control)
  - Linear Z: Up/down movement of end effector (native hardware control)
  - Angular X: Roll rotation around X axis (native hardware control)
  - Angular Y: Pitch rotation around Y axis (native hardware control)
  - Angular Z: Yaw rotation around Z axis (native hardware control)

Test gripper commands (when include_gripper=true):
  # Use standard gripper action interface (position = total opening width):
  ros2 action send_goal /gripper_cmd \
    control_msgs/action/ParallelGripperCommand "{command: {position: [0.05], effort: [10.0]}}"

  # Or use topic interface:
  ros2 topic pub /gripper_command control_msgs/msg/GripperCommand "{position: 0.05, max_effort: 10.0}"

Direct Native Cartesian control (alternative to teleop):
  ros2 topic pub --once /agilex_piper_gpio_controller/target_pose geometry_msgs/msg/PoseStamped "{
    header: {frame_id: 'base_link'},
    pose: {
      position: {x: 0.2, y: 0.0, z: 0.2},
      orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}
    }
  }"

Test extended arm features with GPIO controller:
  # Enable arm functionality:
  ros2 topic pub --once /agilex_piper_gpio_controller/commands \
    control_msgs/msg/DynamicInterfaceGroupValues \
    "{interface_groups: ['arm_admin'], interface_values: [{interface_names: ['enable_arm'], values: [1.0]}]}"

  # Switch between native Cartesian and joint control modes:
  ros2 topic pub --once /agilex_piper_gpio_controller/commands \
    control_msgs/msg/DynamicInterfaceGroupValues \
    "{interface_groups: ['arm_motion_mode'], interface_values: [{interface_names: ['mode'], values: [0.0]}]}"

  # Monitor pose feedback during native Cartesian motion:
  ros2 topic echo /agilex_piper_gpio_controller/gpio_states

Observe the arm moving in Foxglove Studio.

NOTE: Uses hardware-native Cartesian control (bypasses ROS2 controllers for optimal performance)
"""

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

    include_gripper_arg = DeclareLaunchArgument(
        'include_gripper',
        default_value='true',
        description='Include gripper controller and interfaces (true/false)'
    )

    # Get launch configurations
    can_interface = LaunchConfiguration('can_interface')
    include_gripper = LaunchConfiguration('include_gripper')

    # Get package directories
    agilex_piper_pkg_share = get_package_share_directory('agilex_piper_arm_bringup')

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
        }.items()
    )

    # 2. Teleop twist controller node for cartesian pose control
    # SUBSCRIBES: /arm/pose/cmd_vel (geometry_msgs/msg/Twist for cartesian velocity commands)
    #             /current_pose (geometry_msgs/msg/PoseStamped for feedback)
    # PUBLISHES: /agilex_piper_gpio_controller/target_pose (geometry_msgs/msg/PoseStamped)
    teleop_node = Node(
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
            ('current_pose', '/agilex_piper_gpio_controller/current_pose'),

            # Output topics - goes to pose converter which feeds GPIO controller
            ('pose_command', '/agilex_piper_gpio_controller/target_pose'),
        ]
    )

    # Return launch description with all components
    return LaunchDescription([
        # Launch arguments
        can_interface_arg,
        include_gripper_arg,

        # Launch components
        agilex_piper_control_launch,  # Complete Agilex Piper Arm native control stack
        teleop_node,                  # Teleop twist controller for native cartesian control
    ])