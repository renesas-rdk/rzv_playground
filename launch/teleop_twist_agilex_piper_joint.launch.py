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
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import FrontendLaunchDescriptionSource

def generate_launch_description():
    """
    Launch teleop arm control with ROS2 joint trajectory controller and URDF visualization.
    Pipeline: teleop controller → agilex_piper_arm (listen only) → ros2_control joint trajectory controller → hardware interface → urdf visualization

    Topic flow:
    - Teleop controller subscribes to: /arm/joint/cmd_vel, /arm/joint_states, /arm/current_pose
      and publishes: /arm/joint_command
    - Agilex piper arm subscribes to: /arm/joint_command (listen-only mode)
      and publishes: /arm/joint_states, /arm/current_pose, /arm/status
    - Joint trajectory controller subscribes to: /arm/joint_command (via relay)
      and publishes: joint commands to hardware interface
    - Hardware interface publishes: /joint_states
    - URDF state publisher uses /arm/joint_states to visualize the arm
    - Foxglove bridge allows visualization in Foxglove Studio

    Note: Node agilex_piper_arm is in listen-only mode and only publishes information for monitoring arm status.
    """
    # Define package directories
    arm_control_pkg_dir = get_package_share_directory('arm_hand_control')
    agilex_controllers_pkg_dir = get_package_share_directory('agilex_piper_ros2_controllers')

    # Set up launch arguments
    can_interface = LaunchConfiguration('can_interface')
    arm_config = LaunchConfiguration('arm_config_file')

    # Declare launch arguments
    declare_can_interface = DeclareLaunchArgument(
        'can_interface',
        default_value='can2',
        description='CAN interface to use for the arm controller'
    )

    declare_arm_config = DeclareLaunchArgument(
        'arm_config_file',
        default_value=TextSubstitution(text=os.path.join(arm_control_pkg_dir, 'config/arm/agilex_piper.yaml')),
        description='Path to the arm configuration file'
    )

    # Get URDF via xacro
    robot_description_content = Command([
        FindExecutable(name="xacro"), " ",
        PathJoinSubstitution([
            FindPackageShare("agilex_piper_ros2_controllers"),
            "urdf", "piper_ros2_controllers.urdf.xacro",
        ]),
        " can_interface:=", can_interface,
    ])

    robot_description = {"robot_description": robot_description_content}

    # Controller configuration
    robot_controllers = PathJoinSubstitution([
        FindPackageShare("agilex_piper_ros2_controllers"),
        "config", "piper_ros2_controllers.yaml",
    ])

    # Create nodes

    # 1. Teleop controller node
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

    # 2. Arm controller node (listen-only mode)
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
            'arm_enabled': True,
            'motion_mode': 1,    # 1=Joint
            'listen_only': True
        }],
        remappings=[
            # Input command topics
            ('piper/pose_command', '/arm/pose_command'),      # Pose commands
            ('piper/joint_command', '/arm/joint_command'),    # Joint commands

            # Output feedback topics
            ('piper/joint_states', '/arm/joint_states'),      # Joint state
            ('piper/current_pose', '/arm/current_pose'),      # Current end effector pose
            ('piper/status', '/arm/status')                   # Arm status
        ]
    )

    # 3. Controller manager and hardware interface
    # SUBSCRIBES: Receives commands from joint trajectory controller
    # PUBLISHES: Hardware commands to the physical robot
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="both",
    )

    # 4. URDF state publisher
    # SUBSCRIBES: /arm/joint_states
    # PUBLISHES: /tf, /tf_static
    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
        remappings=[
            ('/joint_states', '/arm/joint_states')
        ]
    )

    # 5. Controller spawners
    # 5.1 Joint state broadcaster
    # PUBLISHES: /joint_states
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # 5.2 Joint trajectory controller spawner
    # SUBSCRIBES: /piper_joint_trajectory_controller/joint_trajectory
    # PUBLISHES: Joint commands to hardware interface
    joint_trajectory_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["piper_joint_trajectory_controller", "--controller-manager", "/controller_manager"],
    )

    # 6. Foxglove bridge for visualization in Foxglove Studio
    # BRIDGES: All relevant topics for visualization in Foxglove Studio
    foxglove_bridge_launch = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(
            os.path.join(get_package_share_directory('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml')
        )
    )

    # 7. Topic bridge node to connect the topics
    # SUBSCRIBES: /arm/joint_command
    # PUBLISHES: /piper_joint_trajectory_controller/joint_trajectory
    # Note: This node is needed to keep consistency with the foxglove settings (monitoring /arm/joint_command)
    # and the remapping is not feasible for piper_joint_trajectory_controller in launch file.
    topic_bridge_node = Node(
        package='topic_tools',
        executable='relay',
        name='joint_command_relay',
        parameters=[{
            'input_topic': '/arm/joint_command',
            'output_topic': '/piper_joint_trajectory_controller/joint_trajectory',
            'type': 'trajectory_msgs/msg/JointTrajectory'
        }],
        output='screen'
    )

    # Define launch sequence with proper dependencies
    delay_joint_trajectory_controller_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[joint_trajectory_controller_spawner],
        )
    )

    # Return all nodes in execution order
    return LaunchDescription([
        # Launch arguments
        declare_can_interface,
        declare_arm_config,

        # Nodes
        teleop_node,                          # Teleop controller
        arm_node,                             # Arm controller (listen-only)
        control_node,                         # Controller manager and hardware interface
        robot_state_pub_node,                 # URDF visualization
        joint_state_broadcaster_spawner,      # Joint state broadcaster
        delay_joint_trajectory_controller_spawner,  # Joint trajectory controller (with dependency)
        topic_bridge_node,                    # Topic bridge
        foxglove_bridge_launch,               # Visualization bridge
    ])
