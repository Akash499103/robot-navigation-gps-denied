#!/usr/bin/env python3
"""
Navigation Manager
===================
Central coordinator for the GPS-Denied Navigation System.
Ties together:
  - A* global planner    (/goal_zone -> /astar_path)
  - DWA local controller (/astar_path -> /cmd_vel)
  - ArUco localizer      (/aruco_markers -> /initialpose)
  - Status reporting     (/nav_status)

Flow:
  1. User sends zone via /goal_zone
  2. Manager checks if map is loaded
  3. A* computes path
  4. DWA follows path while avoiding obstacles
  5. ArUco corrections applied automatically along the way
  6. Manager reports ARRIVED when goal reached
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseWithCovarianceStamped
import math
import time


ZONES = {
    "left_corridor":    (-8.50,  3.75),
    "near_stair":       ( 5.00,  3.25),
    "kalpana_room":     (-7.00, 12.75),
    "conference_room":  ( 0.50, -4.00),
    "right_corridor":   (12.00,  3.50),
    "central_open":     ( 0.00,  0.00),
    "top_left":         (-7.00, 11.00),
    "bottom_left":      (-7.00, -7.00),
    "bottom_right":     ( 5.00, -7.00),
    "far_right":        (13.00,  0.00),
}


class NavigationManager(Node):

    def __init__(self):
        super().__init__('navigation_manager')

        # State
        self.robot_x       = 0.0
        self.robot_y       = 0.0
        self.robot_yaw     = 0.0
        self.current_goal  = None
        self.nav_state     = "IDLE"
        self.path_received = False
        self.aruco_fixes   = 0

        # Subscribers
        self.create_subscription(
            String,  '/goal_zone',       self.goal_cb,          10)
        self.create_subscription(
            String,  '/planner_status',  self.planner_status_cb, 10)
        self.create_subscription(
            String,  '/dwa_status',      self.dwa_status_cb,     10)
        self.create_subscription(
            Odometry, '/odom',           self.odom_cb,           10)
        self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',              self.aruco_cb,          10)

        # Publishers
        self.goal_pub   = self.create_publisher(String, '/goal_zone',  10)
        self.status_pub = self.create_publisher(String, '/nav_status', 10)

        # Status timer
        self.create_timer(2.0, self.status_timer)

        self.get_logger().info('=' * 55)
        self.get_logger().info('  Navigation Manager Started')
        self.get_logger().info('  GPS-Denied Indoor Navigation System')
        self.get_logger().info('  Components:')
        self.get_logger().info('    A*  Planner     -> /astar_path')
        self.get_logger().info('    DWA Controller  -> /cmd_vel')
        self.get_logger().info('    ArUco Localizer -> /initialpose')
        self.get_logger().info('  Send goals via: /goal_zone')
        self.get_logger().info('  Monitor via:    /nav_status')
        self.get_logger().info('=' * 55)

    # ── Callbacks ─────────────────────────────────────────────

    def goal_cb(self, msg):
        zone = msg.data.strip().lower().replace(' ', '_')
        if zone not in ZONES:
            self.get_logger().error(f'Unknown zone: {zone}')
            return
        self.current_goal = zone
        self.nav_state    = "PLANNING"
        self.path_received = False
        self.aruco_fixes  = 0
        self.get_logger().info(f'Navigation goal: {zone}')
        self.publish_status(f'PLANNING:{zone}')

    def planner_status_cb(self, msg):
        status = msg.data
        if status.startswith('PATH_FOUND'):
            parts      = status.split(':')
            zone       = parts[1] if len(parts) > 1 else '?'
            waypoints  = parts[2] if len(parts) > 2 else '?'
            self.nav_state     = "NAVIGATING"
            self.path_received = True
            self.get_logger().info(
                f'Path found to [{zone}]: {waypoints} waypoints')
            self.publish_status(f'NAVIGATING:{zone}:{waypoints}wp')

        elif status.startswith('NO_PATH'):
            zone = status.split(':')[1] if ':' in status else '?'
            self.nav_state = "FAILED"
            self.get_logger().error(f'No path to {zone}!')
            self.publish_status(f'FAILED:no_path:{zone}')

    def dwa_status_cb(self, msg):
        status = msg.data
        if status == 'GOAL_REACHED':
            self.nav_state = "ARRIVED"
            self.get_logger().info('=' * 55)
            self.get_logger().info(f'  ARRIVED AT: {self.current_goal}')
            self.get_logger().info(
                f'  Position: ({self.robot_x:.3f}, {self.robot_y:.3f})')
            self.get_logger().info(
                f'  ArUco corrections applied: {self.aruco_fixes}')
            self.get_logger().info('=' * 55)
            self.publish_status(
                f'ARRIVED:{self.current_goal}:'
                f'x={self.robot_x:.2f}:y={self.robot_y:.2f}')
            self.current_goal = None

        elif status.startswith('EMERGENCY_STOP'):
            dist = status.split(':')[1] if ':' in status else '?'
            self.nav_state = "AVOIDING"
            self.get_logger().warn(f'Obstacle avoidance active ({dist}m)')
            self.publish_status(f'AVOIDING:obstacle:{dist}m')

        elif status.startswith('FOLLOWING'):
            self.nav_state = "NAVIGATING"

    def odom_cb(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.robot_yaw = math.atan2(
            2*(q.w*q.z + q.x*q.y),
            1 - 2*(q.y*q.y + q.z*q.z))

    def aruco_cb(self, msg):
        """Called when ArUco localizer publishes a pose correction"""
        self.aruco_fixes += 1
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.get_logger().info(
            f'ArUco correction #{self.aruco_fixes}: '
            f'pose updated to ({x:.3f}, {y:.3f})')

    def status_timer(self):
        """Periodic status log while navigating"""
        if self.nav_state in ("NAVIGATING", "AVOIDING"):
            goal_str = self.current_goal or "?"
            self.get_logger().info(
                f'[{self.nav_state}] Goal: {goal_str} | '
                f'Pos: ({self.robot_x:.2f}, {self.robot_y:.2f}) | '
                f'ArUco fixes: {self.aruco_fixes}')

    def publish_status(self, status):
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)


def main():
    rclpy.init()
    node = NavigationManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
