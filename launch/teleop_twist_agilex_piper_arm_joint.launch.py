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
Launch file for Agilex Piper Arm with teleop twist joint jogging control.

Pipeline: teleop controller → agilex_piper_joint_position_controller → hardware interface

Topic flow:
- Teleop controller subscribes to: /arm/joint/cmd_vel (geometry_msgs/msg/Twist), /joint_states
  and publishes directly to: /agilex_piper_joint_position_controller/commands (std_msgs/msg/Float64MultiArray)
- Joint position controller executes position commands on Agilex Piper Arm hardware
- Foxglove bridge provides web-based visualization

Parameters:
  can_interface (string, default='can2'):
    CAN interface name for hardware communication (e.g., 'can0', 'can1', 'can2').
    Only relevant when use_mock_hardware=false.

  use_mock_hardware (bool, default='false'):
    Enable mock hardware simulation for testing without physical robot.
    Set to 'true' for safe testing and development.

  end_effector (string, default='gripper'):
    Tool mounted on the arm flange: 'gripper', 'probe', or 'none'. Single selection, so
    gripper and probe are mutually exclusive. 'gripper' provides both action (/gripper_cmd)
    and topic (/gripper_command) interfaces.

Usage:
  # For physical robot with CAN interface:
  ros2 launch rzv_playground teleop_twist_agilex_piper_arm_joint.launch.py
  ros2 launch rzv_playground teleop_twist_agilex_piper_arm_joint.launch.py can_interface:=can1

  # For arm-only configuration (no tool):
  ros2 launch rzv_playground teleop_twist_agilex_piper_arm_joint.launch.py end_effector:=none

  # For SIMULATION/TESTING without physical robot (RECOMMENDED for testing):
  ros2 launch rzv_playground teleop_twist_agilex_piper_arm_joint.launch.py use_mock_hardware:=true

  Then connect Foxglove Studio to ws://<foxglove_bridge_ip>:8765

  For optimal Foxglove visualization, import the configuration file:
  config/foxglove/arm_ros2_control.json (contains pre-configured panels and layouts)

Test joint jogging with twist commands:
  # Move joint1 (base rotation, using twist angular.z):
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.2}}"

  # Move joint2 (shoulder, using twist linear.z):
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{linear: {z: 0.2}}"

  # Move joint3 (elbow, using twist linear.y):
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{linear: {y: -0.2}}"

  # Move joint4 (wrist1, using twist linear.x):
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"

  # Move joint5 (wrist2, using twist angular.x):
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{angular: {x: 0.3}}"

  # Move joint6 (wrist3, using twist angular.y):
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{angular: {y: 0.3}}"

  # Move multiple joints simultaneously:
  ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{
    linear: {x: 0.1, y: -0.1, z: 0.1},
    angular: {x: 0.2, y: 0.2, z: 0.2}
  }"

  # Stop all joints:
  ros2 topic pub --once /arm/joint/cmd_vel geometry_msgs/msg/Twist "{
    linear: {x: 0.0, y: 0.0, z: 0.0},
    angular: {x: 0.0, y: 0.0, z: 0.0}
  }"

or publish similar topics from Foxglove Teleop panel

Joint names for Agilex Piper Arm:
  - joint1   (Base rotation)     → Twist angular.z
  - joint2   (Shoulder)          → Twist linear.z
  - joint3   (Elbow)             → Twist linear.y
  - joint4   (Wrist 1)           → Twist linear.x
  - joint5   (Wrist 2)           → Twist angular.x
  - joint6   (Wrist 3)           → Twist angular.y

Twist to Joint Mapping (based on teleop_twist_controller implementation):
  - Joint 1 (joint1): angular.z * joint_vel_scale
  - Joint 2 (joint2): linear.z * joint_vel_scale
  - Joint 3 (joint3): linear.y * joint_vel_scale
  - Joint 4 (joint4): linear.x * joint_vel_scale
  - Joint 5 (joint5): angular.x * joint_vel_scale
  - Joint 6 (joint6): angular.y * joint_vel_scale

Test gripper commands (when end_effector=gripper):
  # Use standard gripper action interface (position = total opening width):
  ros2 action send_goal /gripper_cmd \
    control_msgs/action/ParallelGripperCommand "{command: {position: [0.02], effort: [10.0]}}"

  # Or use topic interface:
  ros2 topic pub /gripper_command control_msgs/msg/GripperCommand "{position: 0.02, max_effort: 10.0}"

Test extended arm features with GPIO controller:
  # Enable arm functionality:
  ros2 topic pub --once /agilex_piper_gpio_controller/commands \
    control_msgs/msg/DynamicInterfaceGroupValues \
    "{interface_groups: ['arm_admin'], interface_values: [{interface_names: ['enable_arm'], values: [1.0]}]}"

  # Monitor current joint positions during movement:
  ros2 topic echo /joint_states

  # Monitor pose feedback during joint movement:
  ros2 topic echo /agilex_piper_gpio_controller/gpio_states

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
    """Generate launch description for Agilex Piper Arm with teleop twist joint jogging."""

    # Declare launch arguments (exposing Agilex Piper Arm sub-launch parameters)
    can_interface_arg = DeclareLaunchArgument(
        'can_interface',
        default_value='can2',
        description='CAN interface for hardware communication'
    )

    use_mock_hardware_arg = DeclareLaunchArgument(
        'use_mock_hardware',
        default_value='false',
        description='Use mock hardware for testing (true/false)'
    )

    end_effector_arg = DeclareLaunchArgument(
        'end_effector',
        default_value='gripper',
        choices=['none', 'gripper', 'probe'],
        description="Tool mounted on the flange: 'gripper', 'probe', or 'none' "
                    "(gripper and probe are mutually exclusive)"
    )

    # Get launch configurations
    can_interface = LaunchConfiguration('can_interface')
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    end_effector = LaunchConfiguration('end_effector')

    # Get package directories
    agilex_piper_pkg_share = get_package_share_directory('agilex_piper_arm_bringup')

    # 1. Include Agilex Piper Arm joint position control launch file
    # This provides the complete robot control stack including:
    # - ros2_control_node with hardware interface
    # - robot_state_publisher for URDF/TF
    # - joint_state_broadcaster
    # - agilex_piper_joint_position_controller
    # - agilex_piper_gripper_action_controller (optional)
    # - foxglove_bridge for visualization
    agilex_piper_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(agilex_piper_pkg_share, 'launch', 'agilex_piper_joint_position_control.launch.py')
        ),
        launch_arguments={
            'can_interface': can_interface,
            'use_mock_hardware': use_mock_hardware,
            'end_effector': end_effector,
        }.items()
    )

    # 2. Teleop twist controller node for joint jogging
    # SUBSCRIBES: /arm/joint/cmd_vel (geometry_msgs/msg/Twist for joint velocity commands)
    #             /joint_states (sensor_msgs/msg/JointState for feedback)
    # PUBLISHES: /agilex_piper_joint_position_controller/commands (std_msgs/msg/Float64MultiArray)
    teleop_node = Node(
        package='arm_hand_control',
        executable='teleop_twist_controller',
        name='teleop_twist_controller',
        output='screen',
        parameters=[{
            'joint_vel_scale': 0.1,
            'joint_names': ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        }],
        remappings=[
            # Input topics
            ('joint/cmd_vel', '/arm/joint/cmd_vel'),
            ('joint_states', '/joint_states'),

            # Output topics
            ('joint_command', '/agilex_piper_joint_position_controller/commands'),
        ]
    )

    # Return launch description with all components
    return LaunchDescription([
        # Launch arguments
        can_interface_arg,
        use_mock_hardware_arg,
        end_effector_arg,

        # Launch components
        agilex_piper_control_launch,  # Complete Agilex Piper Arm control stack
        teleop_node,                  # Teleop twist controller for joint jogging
    ])