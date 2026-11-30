# Maze-Robot (Autonomous SLAM & Navigation in ROS 2)

> **Status:** Active Work in Progress — Robot URDF model, TF tree, and RViz2 visualization are complete; Gazebo LiDAR simulation, `slam_toolbox` mapping, and Nav2 pathfinding are in progress.

An autonomous differential-drive mobile robot built in **ROS 2** (`ament_cmake`) designed to map unknown environments in real time and navigate out of a maze without prior floorplans. The project simulates a custom 3D robot chassis equipped with a 360-degree LiDAR sensor and uses ROS 2's navigation pipeline (`slam_toolbox`, AMCL, and Nav2) to turn raw laser scans and wheel odometry into collision-free escape routes.

## Contents
- [System Architecture & Navigation Loop](#system-architecture--navigation-loop)
- [Robot Hardware Model (URDF / Xacro)](#robot-hardware-model-urdf--xacro)
- [How to Build & Launch](#how-to-build--launch)
- [Development Roadmap & Reflections](#development-roadmap--reflections)

---

## System Architecture & Navigation Loop

To navigate an unknown maze autonomously, the robot operates on a closed-loop ROS 2 sensor-to-actuator pipeline:

```text
  /scan (360° LiDAR) + /odom (Wheel Odometry)
                     │
                     ▼
        slam_toolbox / AMCL Localization
                     │
                     ▼
         /map (2D Occupancy Grid) + Pose
                     │
                     ▼
            Nav2 Path Planner
                     │
                     ▼
       /cmd_vel (Twist: linear.x, angular.z)
                     │
                     ▼
     Differential Drive Kinematics -> New /scan & /odom
```

## Robot Hardware Model (URDF / Xacro)

The simulated robot is defined modularly in src/maze_robot/urdf/maze_robot.urdf.xacro with calculated box, cylinder, and sphere inertia tensors so it behaves accurately in physics simulations:

Chassis (base_link / base_footprint): 0.30 m × 0.20 m × 0.08 m main body (1.0 kg) offset above ground clearance via base_footprint.

Differential Drive (left_wheel_link, right_wheel_link): Two continuous-joint drive wheels (0.05 m radius, 0.12 m lateral offset) generated via reusable Xacro macros.

Front Caster (caster_link): Low-friction spherical support wheel (0.03 m radius) mounted at the front of the chassis for stability.

LiDAR Mount (lidar_link): Top-mounted cylindrical LiDAR unit (0.035 m radius, 0.04 m height) positioned 0.08 m above base_link for unobstructed 360-degree wall detection.
