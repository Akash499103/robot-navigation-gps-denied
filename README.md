# Robot Navigation in GPS-Denied Indoor Environment

A complete autonomous indoor navigation system for a mobile robot that works entirely without GPS.
Built using ROS2, SLAM, A* path planning and ArUco visual localization.

---

## Overview

GPS signals do not penetrate buildings. This project solves that problem by giving a robot
the ability to map its own environment, plan routes through it, avoid obstacles, and correct
its position using visual markers — all without any GPS signal.

The system was developed and validated in a Gazebo simulation of the CDAC Noida ground floor,
and is also being deployed on a physical robot using Raspberry Pi 5.

---

## Features

- LiDAR-based SLAM mapping using SLAM Toolbox
- A* path planning on a 500x500 occupancy grid
- Real-time obstacle avoidance and dynamic replanning
- ArUco marker visual localization for odometry drift correction
- Zone-based navigation interface — press a number, robot goes there
- Same codebase runs on both simulation and real hardware

---

## Tech Stack

- ROS2 Humble (Simulation) / ROS2 Jazzy (Hardware)
- Python 3.10
- Gazebo 11
- OpenCV + ros2_aruco
- SLAM Toolbox
- NumPy, SciPy, Pillow, PyYAML

---

## Hardware (Physical Robot)

- Raspberry Pi 5
- YDLidar X4 Pro
- Arduino UNO (motor control)
- L298N motor driver
- Logitech C270 webcam
- 2x DC gear motors

---

## Navigation Zones (Simulation — CDAC Noida Ground Floor)

| Key | Zone | Coordinates |
|-----|------|-------------|
| 1 | Near Stair | (5.00, 3.25) |
| 2 | Kalpana Mam Room | (-7.00, 11.00) |
| 3 | Conference Room | (0.50, -4.00) |
| 4 | Right Corridor | (10.00, 3.50) |
| 5 | Left Corridor | (-7.00, 3.00) |
| 6 | Reception | (5.00, -7.00) |

---

## Results

- 100% navigation success across all 6 zones in clean-path scenarios
- 93% success in dynamic obstacle replanning trials
- ArUco drift correction from 0.4m error to within 0.05m accuracy
- Replanning latency under 1.5 seconds

---

## Project Structure

    src/
    ├── tag_localizer/             # Main navigation package
    │   ├── arduino_bridge.py      # Motor control + odometry
    │   ├── astar_planner.py       # A* path planning
    │   ├── dwa_controller.py      # Path following + obstacle avoidance
    │   ├── aruco_localizer.py     # Visual localization
    │   ├── camera_publisher.py    # Webcam publisher
    │   └── zone_caller.py         # User interface
    ├── ros2_aruco/                # ArUco marker detection
    ├── ros2_aruco_interfaces/     # ArUco message types
    └── ydlidar_ros2_driver/       # LiDAR driver (patched for Jazzy)
