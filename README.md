# Maze-Robot (Autonomous SLAM & Navigation in ROS 2)

> **Status:** Active Work in Progress — Robot URDF model, TF tree, and RViz2 visualization are complete; Gazebo LiDAR simulation, `slam_toolbox` mapping, and Nav2 pathfinding are in progress.

An autonomous differential-drive mobile robot built in **ROS 2** (`ament_cmake`) designed to map unknown environments in real time and navigate out of a maze without prior floorplans. The project simulates a custom 3D robot chassis equipped with a 360-degree LiDAR sensor and uses ROS 2's navigation pipeline (`slam_toolbox`, AMCL, and Nav2) to turn raw laser scans and wheel odometry into collision-free escape routes.

## Contents
- [Robot Hardware Model (URDF / Xacro)](#robot-hardware-model-urdf--xacro)
- [How to Build & Launch](#how-to-build--launch)
- [Development Roadmap & Reflections](#development-roadmap--reflections)

---


## Robot Hardware Model (URDF / Xacro)

Before testing the robot in a virtual maze, I built a 3D model of it in `src/maze_robot/urdf/maze_robot.urdf.xacro`. I included realistic weight and balance properties for each part so the robot drives, turns, and reacts to bumps just like a real physical rover would:

- **Main Body (`base_link` / `base_footprint`):** A compact rectangular frame (`30 cm × 20 cm × 8 cm`, weighing `1 kg`) lifted off the floor to match the height of its wheels.
- **Two Drive Wheels (`left_wheel_link`, `right_wheel_link`):** A pair of motorized side wheels (`10 cm` across) that spin independently—allowing the robot to drive straight, curve, or spin in place to make tight maze turns.
- **Front Support Caster (`caster_link`):** A small, free-rolling ball wheel at the front that keeps the robot balanced so it doesn't tip forward while accelerating or stopping.
- **360° LiDAR Sensor (`lidar_link`):** A spinning laser scanner mounted on top of the body (`8 cm` above the frame) so it has a clear, 360-degree view to spot maze walls in every direction.

<img width="927" height="892" alt="image" src="https://github.com/user-attachments/assets/489fad9c-2727-4e1e-b337-2d6b3ffb1742" />
image which depicts how the dimensions and physical attributes are painstakingly created for each individual part  


## How to Build & Launch

Prerequisites:
```text
Ubuntu Linux with ROS 2 (Humble or Jazzy)
Required ROS 2 packages: xacro, robot_state_publisher, joint_state_publisher_gui, rviz2, ros_gz_sim, and ros_gz_bridge
```

Build the Workspace:
```text
Bash
# Clone into your ROS 2 workspace src directory
cd ~/ros2_ws/src
git clone [https://github.com/enrique-c1/Maze-Robot.git](https://github.com/enrique-c1/Maze-Robot.git) .

# Build the maze_robot package with colcon
cd ~/ros2_ws
colcon build --packages-select maze_robot
source install/setup.bash
```

## Development Roadmap & Reflections

- [x] **Step 1 — Building the Digital Robot:** Set up the project workspace, designed the 3D robot model with realistic weight and wheel dimensions, and verified how its parts move together in RViz2.
- [ ] **Step 2 — Virtual Maze & Laser Sensor:** Drop the robot into a virtual walled maze in Gazebo and turn on its simulated 360-degree laser scanner so it can "see" walls and track how far its wheels have rolled.
- [ ] **Step 3 — Live Mapping & Maze Escape:** Connect the mapping and navigation tools (`slam_toolbox` and Nav2) so the robot can draw a floorplan of an unknown maze on the fly and steer itself to the exit.

**What I Learned So Far:** Taking the time to give every part of the 3D model realistic weight, balance, and reusable dimensions upfront, instead of cutting corners with placeholder shapes—saves a ton of headache later when switching from a static preview to a full physics simulation where the robot actually has to drive and turn without tipping over.
