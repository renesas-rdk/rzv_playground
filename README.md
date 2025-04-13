# RZV Playground

A collection of launch files for demonstrating and experimenting with RZ/V platform capabilities.

## Overview

This package provides a set of launch files that combine nodes from other packages to create complete demonstration scenarios. It serves as a convenient entry point for testing different capabilities of the RZ/V platform.

## Launch Files

### Vision to Virtual Hands

Demonstrates controlling virtual hands based on real hand tracking:

```bash
ros2 launch rzv_playground vision_to_virtual_hands.launch.py
```

This creates a pipeline:
- Camera input
- Hand detection and landmark estimation
- Hand landmark interpretation
- Virtual hand URDF visualization

### Vision to Physical and Virtual Hands

Demonstrates controlling both virtual and real hands based on camera hand tracking:

```bash
ros2 launch rzv_playground vision_to_physical_and_virtual_hands.launch.py
```

This creates an end-to-end pipeline:
- Camera input via v4l2_camera
- Hand landmark estimation using MediaPipe model
- Visualization of hand landmarks and bounding boxes
- Hand landmark interpretation for control
- Virtual hand visualization through URDF
- Physical hand control of the Inspire RH56 DexHand via serial connection

### Gesture to Virtual Hands

Demonstrates controlling virtual hands based on predefined gestures:

```bash
ros2 launch rzv_playground gesture_to_virtual_hands.launch.py
```

This creates a pipeline:
- Gesture-based hand control
- Virtual right and left hand URDF visualization
- World reference frames for hand positioning

### Gesture to Physical and Virtual Hands

Demonstrates controlling both virtual and physical hands based on predefined gestures:

```bash
ros2 launch rzv_playground gesture_to_physical_and_virtual_hands.launch.py
```

This creates a pipeline:
- Gesture-based hand control
- Virtual hand state publishers for right and left hands
- World reference frames for hand positioning
- Physical hand control of the Inspire RH56 DexHand via serial connection

## Package Dependencies

The package depends on several components:
- `rzv_model`: Core models for detection and pose estimation
- `rzv_pose_estimation`: Hand landmark detection and tracking
- `foxglove_keypoint_publisher`: Visualization of detection results
- `arm_hand_control`: Interfaces for controlling robotic hands
- `inspire_rh56_urdf`: 3D models for the Inspire RH56 DexHand
- `v4l2_camera`: Camera interface
- `foxglove_bridge`: Visualization bridge for Foxglove Studio

## Integration with Foxglove Studio

All visualization topics are compatible with Foxglove Studio for intuitive visual feedback. Open Foxglove Studio and connect to your ROS2 environment to view the visualization topics.

The launch files include the Foxglove Bridge node, which creates a WebSocket server that Foxglove Studio can connect to for real-time visualization of:
- Hand landmark points
- Bounding boxes
- URDF models of the virtual hands
- TF transformations
