#!/bin/bash
# ============================================================
#  TurtleBot3 Waffle - MAPPING MODE
#  Launches: Gazebo, Robot, SLAM, Safe Teleop, RViz
#  Does NOT launch: Nav2, ArUco, Frontier Explorer
#  Use W/A/S/D to drive - S key = instant dead stop
# ============================================================

echo "=========================================="
echo "  Killing all leftover processes..."
echo "=========================================="
pkill -9 -f "gzserver"     2>/dev/null
pkill -9 -f "gzclient"     2>/dev/null
pkill -9 -f "gazebo"       2>/dev/null
pkill -9 -f "rviz2"        2>/dev/null
pkill -9 -f "ros2"         2>/dev/null
pkill -9 -f "slam_toolbox" 2>/dev/null
pkill -9 -f "safe_teleop"  2>/dev/null
pkill -9 -f "robot_state"  2>/dev/null
pkill -9 -f "spawn_entity" 2>/dev/null
sleep 3
ros2 daemon stop 2>/dev/null
sleep 1
ros2 daemon start 2>/dev/null
sleep 1

WORLD="/home/cdac/robot/original.world"
URDF="/opt/ros/humble/share/turtlebot3_gazebo/urdf/turtlebot3_waffle.urdf"
MODEL="/opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_waffle/model.sdf"

open_term() {
    gnome-terminal --tab --title="$1" -- bash -c "$2; exec bash" &
    sleep 0.5
}

echo "=========================================="
echo "  TurtleBot3 Waffle - MAPPING MODE"
echo "=========================================="

# ── 1. Gazebo ──────────────────────────────────────────────
echo "[1/5] Starting Gazebo..."
open_term "1-Gazebo" \
    "source /opt/ros/humble/setup.bash && \
     source /home/cdac/robot/install/setup.bash && \
     export TURTLEBOT3_MODEL=waffle && \
     ros2 launch gazebo_ros gazebo.launch.py world:=$WORLD"
sleep 6

# ── 2. Robot State Publisher ───────────────────────────────
echo "[2/5] Starting Robot State Publisher..."
open_term "2-StatePublisher" \
    "source /opt/ros/humble/setup.bash && \
     source /home/cdac/robot/install/setup.bash && \
     export TURTLEBOT3_MODEL=waffle && \
     ros2 run robot_state_publisher robot_state_publisher \
     --ros-args -p use_sim_time:=true \
     -p robot_description:=\"\$(cat $URDF)\""
sleep 2

# ── 3. Spawn Robot ─────────────────────────────────────────
echo "[3/5] Spawning Robot..."
open_term "3-SpawnRobot" \
    "source /opt/ros/humble/setup.bash && \
     source /home/cdac/robot/install/setup.bash && \
     ros2 run gazebo_ros spawn_entity.py \
     -entity tb3 -file $MODEL -x 0 -y 0 -z 0.1 && \
     echo '=== Robot Spawned! Close this tab ===' && read"
sleep 4

# ── 4. SLAM Toolbox ────────────────────────────────────────
echo "[4/5] Starting SLAM..."
open_term "4-SLAM" \
    "source /opt/ros/humble/setup.bash && \
     source /home/cdac/robot/install/setup.bash && \
     ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true"
sleep 3

# ── 5. Safe Teleop (pendulum fix) ─────────────────────────
echo "[5/5] Starting Safe Teleop..."
open_term "5-SafeTeleop" \
    "source /opt/ros/humble/setup.bash && \
     source /home/cdac/robot/install/setup.bash && \
     python3 /home/cdac/robot/safe_teleop.py"
sleep 2

# ── 6. RViz ───────────────────────────────────────────────
echo "[6/5] Starting RViz..."
open_term "6-RViz" \
    "source /opt/ros/humble/setup.bash && \
     source /home/cdac/robot/install/setup.bash && \
     ros2 run rviz2 rviz2"
sleep 2

echo ""
echo "=========================================="
echo "  ALL LAUNCHED - MAPPING MODE READY"
echo "=========================================="
echo "  RViz: Add Map topic=/map, Fixed Frame=map"
echo "  Controls: W=forward S=STOP A=left D=right"
echo "  S key will DEAD STOP robot instantly"
echo ""
echo "  When map is complete, save it with:"
echo "  ros2 run nav2_map_server map_saver_cli -f ~/robot/maps/my_map"
echo "=========================================="
echo ""

# ── Teleop runs in THIS terminal ──────────────────────────
source /opt/ros/humble/setup.bash
source /home/cdac/robot/install/setup.bash
ros2 run turtlebot3_teleop teleop_keyboard \
    --ros-args --remap cmd_vel:=cmd_vel_raw
