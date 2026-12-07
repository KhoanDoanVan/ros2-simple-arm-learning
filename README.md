# ROS 2 Simple Arm Learning

![ROS 2 Simple Arm in Gazebo and RViz](<assets/Screenshot from 2026-12-07 18-10-08.png>)

A beginner-friendly ROS 2 project for building and simulating a simple robotic arm from scratch with URDF/Xacro, Gazebo Sim, and RViz.

## Current Features

- A robotic arm with shoulder, elbow, wrist, and two gripper fingers
- URDF/Xacro robot description
- Gazebo worlds with a table and basic objects
- Robot spawning with `ros_gz_sim`
- Gazebo-to-ROS bridge for `/clock` and `/joint_states`
- Robot and TF visualization in RViz

## Environment

- Ubuntu 24.04 LTS ARM64
- ROS 2 Jazzy
- Gazebo Harmonic
- RViz 2
- VMware Fusion on Apple Silicon

## Build

```bash
cd ~/Documents/ROS2/ros2-simple-arm-learning

source /opt/ros/jazzy/setup.bash

colcon build \
  --symlink-install \
  --packages-select ros2_simple_arm

source install/setup.bash
```

## Run

Launch the robot in the full world:

```bash
env -u WAYLAND_DISPLAY \
QT_QPA_PLATFORM=xcb \
ros2 launch ros2_simple_arm spawn_robot.launch.py \
  world:=world.sdf \
  z:=1.04
```

Launch it in the empty world:

```bash
env -u WAYLAND_DISPLAY \
QT_QPA_PLATFORM=xcb \
ros2 launch ros2_simple_arm spawn_robot.launch.py \
  world:=empty.sdf \
  z:=0.025
```

The project uses the Ogre render engine for better compatibility with VMware Fusion.

## Package Structure

```text
ros2_simple_arm/
├── config/    # Gazebo bridge configuration
├── launch/    # RViz, Gazebo, and robot launch files
├── meshes/    # Optional 3D models
├── rviz/      # RViz configurations
├── urdf/      # Xacro description and Gazebo plugins
└── worlds/    # Gazebo world files
```

## Learning Goals

This repository documents my progress in learning:

- Robot links and joints
- URDF and Xacro
- Gazebo simulation
- ROS 2 and Gazebo topic bridging
- Joint-state publishing
- TF and RViz visualization
- ROS 2 Control and MoveIt

## Credits

Based on the [MOGI-ROS Simple Arm](https://github.com/MOGI-ROS/Week-9-10-Simple-arm) learning project.