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

### Vision to Real and Virtual Hands

Demonstrates controlling both virtual and real hands based on camera hand tracking:

```bash
ros2 launch rzv_playground vision_to_real_and_virtual_hands.launch.py
```

This creates an end-to-end pipeline:
- Camera input via v4l2_camera
- Hand landmark estimation using MediaPipe model
- Visualization of hand landmarks and bounding boxes
- Hand landmark interpretation for control
- Virtual hand visualization through URDF
- Real hand control of the Inspire RH56 DexHand via serial connection

## Integration with Foxglove Studio

All visualization topics are compatible with Foxglove Studio for intuitive visual feedback. Open Foxglove Studio and connect to your ROS2 environment to view the visualization topics.
