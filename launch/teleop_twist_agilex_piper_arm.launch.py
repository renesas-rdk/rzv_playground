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
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from launch.launch_description_sources import FrontendLaunchDescriptionSource
import xacro

def generate_launch_description():
    """
    Launch teleop arm control with URDF visualization.
    Pipeline: teleop controller → arm controller → urdf visualization

    Topic flow:
    - Teleop controller subscribes to: /arm/pose/cmd_vel, /arm/joint/cmd_vel, /arm/joint_states, /arm/current_pose
      and publishes: /arm/pose_command, /arm/joint_command
    - Arm controller subscribes to: /arm/pose_command, /arm/joint_command
      and publishes: /arm/joint_states, /arm/current_pose, /arm/status
    - URDF state publisher uses /arm/joint_states to visualize the arm
    - Foxglove bridge allows visualization in Foxglove Studio

    Note: Set parameter '/agilex_piper_arm.motion_mode' to 0 for cartesian control and 1 for joint control.
    """
    # Define package directories
    arm_control_pkg_dir = get_package_share_directory('arm_hand_control')
    agilex_piper_pkg_dir = get_package_share_directory('agilex_piper_urdf')

    # Set up launch arguments
    arm_config = LaunchConfiguration('arm_config_file')
    can_interface = LaunchConfiguration('can_interface')
    arm_enabled = LaunchConfiguration('arm_enabled')
    motion_mode = LaunchConfiguration('motion_mode')
    listen_only = LaunchConfiguration('listen_only')

    # Declare launch arguments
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
        default_value='1',
        description='Motion mode: 0=Cartesian, 1=Joint'
    )

    declare_listen_only = DeclareLaunchArgument(
        'listen_only',
        default_value='false',
        description='If true, commands will be received but not executed'
    )

    # 1. Create teleop controller node
    # SUBSCRIBES: /arm/pose/cmd_vel, /arm/joint/cmd_vel, /arm/joint_states, /arm/current_pose
    # PUBLISHES: /arm/pose_command, /arm/joint_command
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
            # Input topics
            ('pose/cmd_vel', '/arm/pose/cmd_vel'),      # Pose twist commands
            ('joint/cmd_vel', '/arm/joint/cmd_vel'),    # Joint twist commands
            ('joint_states', '/arm/joint_states'),      # Joint state feedback
            ('current_pose', '/arm/current_pose'),      # Current end effector pose

            # Output topics
            ('pose_command', '/arm/pose_command'),      # Pose commands
            ('joint_command', '/arm/joint_command'),    # Joint commands
        ]
    )

    # 2. Create arm controller node
    # SUBSCRIBES: /arm/pose_command, /arm/joint_command
    # PUBLISHES: /arm/joint_states, /arm/current_pose, /arm/status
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
            # Input command topics
            ('piper/pose_command', '/arm/pose_command'),      # Pose commands
            ('piper/joint_command', '/arm/joint_command'),    # Joint commands
            ('piper/gripper_command', '/arm/gripper_command'),# Gripper commands

            # Output feedback topics
            ('piper/joint_states', '/arm/joint_states'),      # Joint state
            ('piper/gripper_joint_states', '/arm/gripper_joint_states'),  # Gripper joint state
            ('piper/current_pose', '/arm/current_pose'),      # Current end effector pose
            ('piper/status', '/arm/status')                   # Arm status
        ]
    )

    # 3. URDF state publisher for visualization
    # SUBSCRIBES: /arm/joint_states
    # PUBLISHES: /tf, /tf_static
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

    # 4. Foxglove bridge for visualization in Foxglove Studio
    # BRIDGES: All relevant topics for visualization in Foxglove Studio
    foxglove_bridge_launch = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(
            os.path.join(get_package_share_directory('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml')
        )
    )

    # Return all nodes in execution order
    return LaunchDescription([
        # Launch arguments
        declare_arm_config,
        declare_can_interface,
        declare_arm_enabled,
        declare_control_mode,
        declare_listen_only,

        # Nodes
        teleop_node,                  # Teleop controller
        arm_node,                     # Arm controller
        robot_state_publisher,        # URDF visualization
        foxglove_bridge_launch,       # Visualization bridge
    ])
