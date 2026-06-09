#!/bin/bash
echo "=========================================="
echo "  Killing all leftover processes..."
echo "=========================================="
pkill -9 -f "gzserver"       2>/dev/null
pkill -9 -f "gzclient"       2>/dev/null
pkill -9 -f "gazebo"         2>/dev/null
pkill -9 -f "rviz2"          2>/dev/null
pkill -9 -f "ros2"           2>/dev/null
pkill -9 -f "slam_toolbox"   2>/dev/null
pkill -9 -f "safe_teleop"    2>/dev/null
pkill -9 -f "robot_state"    2>/dev/null
pkill -9 -f "spawn_entity"   2>/dev/null
pkill -9 -f "astar_planner"  2>/dev/null
pkill -9 -f "dwa_controller" 2>/dev/null
pkill -9 -f "aruco"          2>/dev/null
sleep 3
ros2 daemon stop 2>/dev/null
sleep 1
ros2 daemon start 2>/dev/null
sleep 1

WORLD="/home/cdac/robot/original.world"
URDF="/opt/ros/humble/share/turtlebot3_gazebo/urdf/turtlebot3_waffle.urdf"
MODEL="/opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_waffle/model.sdf"
ROS="source /opt/ros/humble/setup.bash && source /home/cdac/robot/install/setup.bash && export TURTLEBOT3_MODEL=waffle"

open_term() {
    gnome-terminal --tab --title="$1" -- bash -c "$2; exec bash" &
    sleep 0.5
}

echo "=========================================="
echo "  GPS-Denied Navigation - FULL LAUNCH"
echo "=========================================="

echo "[1/8] Gazebo..."
open_term "1-Gazebo" \
    "$ROS && ros2 launch gazebo_ros gazebo.launch.py world:=$WORLD"
sleep 6

echo "[2/8] Robot State Publisher..."
open_term "2-StatePublisher" \
    "$ROS && ros2 run robot_state_publisher robot_state_publisher \
     --ros-args -p use_sim_time:=true \
     -p robot_description:=\"\$(cat $URDF)\""
sleep 2

echo "[3/8] Spawning Robot at open space (-5, 3)..."
open_term "3-SpawnRobot" \
    "$ROS && ros2 run gazebo_ros spawn_entity.py \
     -entity tb3 -file $MODEL -x -2.0 -y -5.0 -z 0.1 && \
     echo 'Spawned! Close this tab.' && read"
sleep 4

echo "[4/8] SLAM Toolbox..."
open_term "4-SLAM" \
    "$ROS && ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true"
sleep 3

echo "[5/8] ArUco Localizer..."
open_term "5-ArUcoLocalizer" \
    "$ROS && ros2 run tag_localizer aruco_localizer"
sleep 2

echo "[6/8] A* Planner..."
open_term "6-AStarPlanner" \
    "$ROS && ros2 run tag_localizer astar_planner"
sleep 2

echo "[7/8] DWA Controller..."
open_term "7-DWAController" \
    "$ROS && ros2 run tag_localizer dwa_controller"
sleep 2

echo "[8/8] RViz..."
open_term "8-RViz" \
    "$ROS && ros2 run rviz2 rviz2"
sleep 2

echo "=========================================="
echo "  ALL SYSTEMS LAUNCHED!"
echo "  Starting Zone Caller..."
echo "=========================================="
sleep 2
source /opt/ros/humble/setup.bash
source /home/cdac/robot/install/setup.bash
ros2 run tag_localizer zone_caller
