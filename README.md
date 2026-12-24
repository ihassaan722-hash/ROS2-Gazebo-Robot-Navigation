# ROS 2 & Gazebo — TurtleBot3 Navigation and Simulation

**ROS 2 Jazzy · Gazebo Harmonic · RViz 2 · Python · TurtleBot3 Burger**

An academic robotics exploration focused on ROS 2 communication, simulated mobile robots, 360° LiDAR sensing, odometry, and navigation-controller behavior. This repository packages **reference-level examples** for inspecting sensor data, following a selected goal, and reacting to nearby obstacles in Gazebo.

## What you can explore

- **LiDAR perception:** Read `/scan` data and inspect the closest valid measurements in front, left, and right sectors.
- **Odometry-based goal following:** Use `/odom` and `/goal_pose` to calculate distance and heading error, align the robot, and move toward a selected target.
- **Reactive obstacle avoidance:** Change between forward, turning, and in-place rotation states according to LiDAR clearance.
- **ROS 2 messaging:** Work with nodes, topics, publishers, subscribers, QoS, parameters, and velocity commands.
- **Simulation visualization:** View the TurtleBot3 model, LiDAR rays, odometry, and state markers in RViz 2.

## Architecture

```mermaid
flowchart LR
    G[Gazebo Harmonic / TurtleBot3] -->|LaserScan /scan| C[Navigation demo nodes]
    G -->|Odometry /odom| C
    R[RViz goal /goal_pose] --> C
    C -->|TwistStamped /cmd_vel| G
    C -->|State and markers| V[RViz 2]
```

The examples include two **separate baseline controllers**: a goal follower that does **not** avoid obstacles, and a reactive obstacle avoider that does **not** perform goal-directed planning. They should not be described as a finished autonomous navigation solution.

## Repository structure

```text
src/turtlebot3_nav_demo/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/
├── launch/simulation.launch.py
├── rviz/navigation.rviz
└── turtlebot3_nav_demo/
    ├── robot_utils.py          # LiDAR sector helper, angular math, velocity publisher
    ├── scan_inspector.py       # Front/left/right LiDAR measurements
    ├── goal_navigator.py       # Odometry-based goal follower (no obstacle avoidance)
    └── obstacle_avoider.py     # Reactive LiDAR-based obstacle avoidance (no goal planner)
```

## Environment

The original materials target **Ubuntu 24.04 LTS**, **ROS 2 Jazzy**, **Gazebo Harmonic**, and the **TurtleBot3 Burger**. You need a functioning ROS 2 installation and TurtleBot3 Gazebo simulation packages. These examples were reorganized for a standalone educational demonstration; a live ROS/Gazebo run has **not** been re-tested after repackaging.

## Build and run

After installing ROS 2 Jazzy, Gazebo integration and TurtleBot3 simulation dependencies on Ubuntu:

```bash
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=burger
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/ihassaan722-hash/ROS2-Gazebo-Robot-Navigation.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Launch the simulated robot with the reactive avoidance baseline:

```bash
ros2 launch turtlebot3_nav_demo simulation.launch.py controller:=obstacle_avoider
```

Or launch the go-to-goal baseline and select a goal in RViz with **2D Goal Pose**:

```bash
ros2 launch turtlebot3_nav_demo simulation.launch.py controller:=goal_navigator
```

For sensor inspection or manual operation:

```bash
ros2 run turtlebot3_nav_demo scan_inspector
ros2 launch turtlebot3_nav_demo simulation.launch.py controller:=none
```

The code relies on the standard ROS 2 message packages, `rclpy`, `turtlebot3_gazebo`, and `rviz2` (plus the Gazebo-to-ROS bridge supplied by the TurtleBot3 simulation environment). If the simulation package is missing, install/build the TurtleBot3 simulation for your ROS distribution before launching.

## Key ROS topics

| Topic | Message type | Purpose |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | 360° LiDAR readings |
| `/odom` | `nav_msgs/Odometry` | Estimated robot position and orientation |
| `/goal_pose` | `geometry_msgs/PoseStamped` | Goal selected in RViz |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | Velocity commands on ROS 2 Jazzy |
| `/robot/state` | `std_msgs/String` | Controller state |
| `/robot/safety_zone` | `visualization_msgs/Marker` | Reactive safety-zone display |
| `/navigator/intent` | `visualization_msgs/Marker` | Goal-following direction marker |

## Learning and source note

This repository is based on **reference code supplied for a university robotics practical**. The package name and launch setup were reorganized for readability, and instructor-specific scoring utilities were intentionally omitted. It demonstrates the tools and reference algorithms studied; it **does not claim original authorship of those starter algorithms**, successful mission completion, experimental performance results, or deployment on physical hardware. Only syntax checks have been performed on this repackaged version.

## Author

**Muhammad Hassaan Bin Imran** — BS Artificial Intelligence, FAST-NUCES Islamabad  
[GitHub](https://github.com/ihassaan722-hash) · [LinkedIn](https://www.linkedin.com/in/hassaan-imran-/)
