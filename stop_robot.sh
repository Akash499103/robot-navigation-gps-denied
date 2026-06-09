#!/bin/bash
echo "Killing all ROS2 / Gazebo processes..."
pkill -9 -f "gzserver"     2>/dev/null
pkill -9 -f "gzclient"     2>/dev/null
pkill -9 -f "gazebo"       2>/dev/null
pkill -9 -f "rviz2"        2>/dev/null
pkill -9 -f "ros2"         2>/dev/null
pkill -9 -f "robot_state"  2>/dev/null
pkill -9 -f "slam_toolbox" 2>/dev/null
pkill -9 -f "aruco"        2>/dev/null
pkill -9 -f "tag_localizer" 2>/dev/null
pkill -9 -f "aruco_localizer" 2>/dev/null
pkill -9 -f "safe_teleop"  2>/dev/null
pkill -9 -f "spawn_entity" 2>/dev/null
sleep 2
ros2 daemon stop 2>/dev/null
ros2 daemon start 2>/dev/null
echo "Done! All clear."
