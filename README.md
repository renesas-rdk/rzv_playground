# RZ/V Playground

Collection of demonstration and teleoperation launch files for robotic arm and hand systems on the RZ/V platform.

## Overview

This package provides comprehensive launch files for various robotic systems, featuring:

- **Hand pose teleoperation**: Vision-based control using MediaPipe hand tracking
- **Teleop twist control**: Keyboard/gamepad control for both cartesian and joint space
- **Multi-robot support**: Agilex Piper Arm, SO ARM101, and various hand configurations
- **Visualization**: Foxglove Studio integration for real-time monitoring
- **Safety features**: Mock hardware mode for testing without physical robots
- **Eye to/in hand calibration**: Hand-eye calibration setup with RealSense camera

## Launch Files

### Hand Pose Teleoperation

#### `hand_palm_pose_teleop_inspire_hand.launch.py`
Complete vision-based teleoperation system with Agilex Piper Arm + Inspire RH56 Hand.
- Camera-based hand landmark detection
- Real-time pose conversion to arm commands
- Gesture-based gripper control

#### `hand_palm_pose_teleop_piper_gripper.launch.py`
Vision-based teleoperation with Agilex Piper Arm + built-in gripper.
- Similar to Inspire hand version but for integrated gripper
- Supports both hardware control and MuJoCo simulation companion mode

### Twist Teleoperation

#### Agilex Piper Arm
- `teleop_twist_agilex_piper_arm_cartesian.launch.py`: Cartesian space control (supports MuJoCo companion mode)
- `teleop_twist_agilex_piper_arm_joint.launch.py`: Joint space control
- `teleop_twist_agilex_piper_arm_native_cartesian.launch.py`: Hardware-native cartesian control

#### SO ARM101
- `teleop_twist_so_arm101_cartesian.launch.py`: Cartesian space control
- `teleop_twist_so_arm101_joint.launch.py`: Joint space control

### Hand Eye Calibration

- `handeye_calibration_agilex_piper_arm_realsense.launch.py`: Hand-eye calibration setup using RealSense camera and Agilex Piper Arm.

## Usage Examples

### Basic Operation
```bash
# For testing with mock hardware (recommended first run)
ros2 launch rzv_playground teleop_twist_agilex_piper_arm_cartesian.launch.py use_mock_hardware:=true

# For physical robot
ros2 launch rzv_playground teleop_twist_agilex_piper_arm_cartesian.launch.py

# For MuJoCo simulation companion (when MuJoCo runs on PC host)
ros2 launch rzv_playground teleop_twist_agilex_piper_arm_cartesian.launch.py \
  bringup_launch_file:=agilex_piper_mujoco_cartesian_control.launch.py

# Vision-based control
ros2 launch rzv_playground hand_palm_pose_teleop_inspire_hand.launch.py use_mock_hardware:=true

# Vision-based control with MuJoCo
ros2 launch rzv_playground hand_palm_pose_teleop_piper_gripper.launch.py \
  bringup_launch_file:=agilex_piper_mujoco_cartesian_control.launch.py
```

### Manual Control
```bash
# Cartesian movement
ros2 topic pub --rate 10 /arm/pose/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1, y: 0.1, z: 0.1}}"

# Joint movement
ros2 topic pub --rate 10 /arm/joint/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.2}}"

# Gripper control
ros2 action send_goal /gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {position: [0.05], effort: [10.0]}}"
```

### Hand Eye Calibration

For more details on hand-eye calibration setup, refer to the <TODO: link to hand-eye calibration documentation>.

## Dependencies

- **Vision Processing**: rzv_pose_estimation, v4l2_camera
- **Robot Control**: agilex_piper_arm_bringup, so_arm101_bringup, arm_hand_control
- **Hand Systems**: piper_arm_inspire_hand_bringup, piper_arm_ruiyan_hand_bringup
- **Visualization**: foxglove_bridge, foxglove_keypoint_publisher
- **Core**: launch_ros, ament_cmake

## Safety Notes

- Always test with `use_mock_hardware:=true` first
- Ensure proper CAN/serial interface configuration
- Use emergency stop capabilities when available
- Monitor robot movement in Foxglove Studio
- Check workspace limits and safety zones

## Foxglove Studio Integration

All launch files include Foxglove Bridge for real-time visualization:
1. Connect to `ws://<robot_ip>:8765`
2. Import pre-configured layouts from `config/foxglove/`
3. Monitor joint states, poses, and camera feeds
4. Use built-in teleop panels for manual control

## Hardware Configuration

### Agilex Piper Arm
- CAN interface (default: can2)
- Support for mock hardware testing
- Optional gripper integration
- MuJoCo simulation companion mode (use `bringup_launch_file:=agilex_piper_mujoco_cartesian_control.launch.py`)

### SO ARM101
- Serial interface (default: /dev/ttyACM0)
- USB or USB-to-serial connection
- Joint calibration file support

### Hand Systems
- Inspire RH56: Serial communication (default: /dev/ttyUSB0)
- Multiple finger configurations (2-finger, 3-finger)
- Configurable mapping files
