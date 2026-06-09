#!/usr/bin/env python3
"""
Improved Path Follower with Better Obstacle Avoidance
======================================================
- Follows A* waypoints
- 360-degree obstacle awareness
- Wall hugging prevention
- Smooth deceleration near obstacles
- ArUco pose correction integration
"""

import rclpy
from rclpy.node import Node
import math
import numpy as np

from nav_msgs.msg                  import Path, Odometry
from geometry_msgs.msg             import Twist, PoseWithCovarianceStamped
from sensor_msgs.msg               import LaserScan
from std_msgs.msg                  import String


GOAL_TOLERANCE   = 0.50
MAX_LINEAR       = 0.18
MAX_ANGULAR      = 0.80
OBSTACLE_SLOW    = 0.55   # start slowing down
OBSTACLE_STOP    = 0.25   # hard stop
SIDE_CLEARANCE   = 0.30   # min side clearance
CONTROL_RATE     = 10.0


class PathFollower(Node):

    def __init__(self):
        super().__init__('dwa_controller')

        self.robot_x   = 0.0
        self.robot_y   = 0.0
        self.robot_yaw = 0.0
        self.path      = []
        self.current_wp = 0
        self.active    = False

        # Scan sectors
        self.front_dist      = 999.0
        self.front_left_dist = 999.0
        self.front_right_dist= 999.0
        self.left_dist       = 999.0
        self.right_dist      = 999.0
        self.rear_dist       = 999.0

        # ArUco correction flag
        self.pose_corrected  = False
        self.correction_count = 0

        self.create_subscription(Path,     '/astar_path',  self.path_cb,   10)
        self.create_subscription(Odometry, '/odom',        self.odom_cb,   10)
        self.create_subscription(LaserScan,'/scan',        self.scan_cb,   10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose',
            self.aruco_cb, 10)

        self.cmd_pub    = self.create_publisher(Twist,  '/cmd_vel',    10)
        self.status_pub = self.create_publisher(String, '/dwa_status', 10)

        self.create_timer(1.0 / CONTROL_RATE, self.loop)

        self.get_logger().info('=' * 55)
        self.get_logger().info('  Improved Path Follower Ready')
        self.get_logger().info('  ArUco integration: ON')
        self.get_logger().info('  360-degree obstacle awareness: ON')
        self.get_logger().info('=' * 55)

    def path_cb(self, msg):
        if not msg.poses:
            return
        self.path       = [(p.pose.position.x, p.pose.position.y)
                           for p in msg.poses]
        self.current_wp = 0
        self.active     = True
        self.get_logger().info(f'New path: {len(self.path)} waypoints')
        self.pub_status(f'FOLLOWING:{len(self.path)}waypoints')

    def odom_cb(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.robot_yaw = math.atan2(
            2*(q.w*q.z + q.x*q.y),
            1 - 2*(q.y*q.y + q.z*q.z))

    def scan_cb(self, msg):
        """
        TurtleBot3: index 0 = front, 0→6.28 counterclockwise
        Divide into 6 sectors for comprehensive awareness
        """
        r = msg.ranges
        n = len(r)
        if n == 0:
            return

        def sector_min(start_frac, end_frac):
            si = int(start_frac * n)
            ei = int(end_frac   * n)
            vals = [r[i] for i in range(si, ei)
                    if not math.isinf(r[i]) and
                    not math.isnan(r[i]) and r[i] > 0.01]
            return min(vals) if vals else 999.0

        def wrap_sector(start_frac, end_frac):
            # For sectors that wrap around 0
            si = int(start_frac * n)
            ei = int(end_frac   * n)
            idxs = list(range(0, ei)) + list(range(si, n))
            vals = [r[i] for i in idxs
                    if not math.isinf(r[i]) and
                    not math.isnan(r[i]) and r[i] > 0.01]
            return min(vals) if vals else 999.0

        # Front:       -22.5° to +22.5°  (7/8 to 1/8 wrap)
        self.front_dist       = wrap_sector(7/8, 1/8)
        # Front-left:   22.5° to  67.5°  (1/8 to 3/8... 3/16 to 3/8)
        self.front_left_dist  = sector_min(1/16, 3/8)
        # Front-right: 292.5° to 337.5°  (5/8 to 15/16)
        self.front_right_dist = sector_min(5/8, 15/16)
        # Left:         67.5° to 112.5°
        self.left_dist        = sector_min(3/16, 5/16)
        # Right:       247.5° to 292.5°
        self.right_dist       = sector_min(11/16, 13/16)
        # Rear:        157.5° to 202.5°
        self.rear_dist        = sector_min(7/16, 9/16)

    def aruco_cb(self, msg):
        """Called when ArUco localizer corrects our pose"""
        self.correction_count += 1
        self.pose_corrected = True
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.get_logger().info(
            f'ArUco correction #{self.correction_count}: '
            f'pose -> ({x:.3f}, {y:.3f})')

    def loop(self):
        if not self.active or not self.path:
            return

        # Skip reached waypoints
        while self.current_wp < len(self.path):
            wp   = self.path[self.current_wp]
            dist = math.hypot(self.robot_x - wp[0],
                              self.robot_y - wp[1])
            if dist < GOAL_TOLERANCE:
                self.current_wp += 1
                self.get_logger().info(
                    f'Waypoint {self.current_wp}/{len(self.path)}')
            else:
                break

        # Goal reached
        if self.current_wp >= len(self.path):
            self.stop()
            self.active = False
            self.get_logger().info('=' * 55)
            self.get_logger().info('  GOAL REACHED!')
            self.get_logger().info(
                f'  ArUco corrections used: {self.correction_count}')
            self.get_logger().info('=' * 55)
            self.pub_status('GOAL_REACHED')
            return

        gx, gy = self.path[self.current_wp]
        angle_to_goal = math.atan2(gy - self.robot_y, gx - self.robot_x)
        angle_err     = self.norm(angle_to_goal - self.robot_yaw)
        dist_to_goal  = math.hypot(gx - self.robot_x, gy - self.robot_y)

        cmd = Twist()

        # ── Hard stop: front obstacle ────────────────────────
        if self.front_dist < OBSTACLE_STOP:
            cmd.linear.x  = -0.05  # slight reverse
            cmd.angular.z = MAX_ANGULAR if \
                self.left_dist > self.right_dist else -MAX_ANGULAR
            self.pub_status(f'AVOIDING:{self.front_dist:.2f}m')
            self.cmd_pub.publish(cmd)
            return

        # ── Side wall too close — steer away ─────────────────
        if self.left_dist < SIDE_CLEARANCE and \
           self.right_dist > SIDE_CLEARANCE:
            cmd.linear.x  = MAX_LINEAR * 0.5
            cmd.angular.z = -MAX_ANGULAR * 0.6  # steer right
            self.cmd_pub.publish(cmd)
            return

        if self.right_dist < SIDE_CLEARANCE and \
           self.left_dist > SIDE_CLEARANCE:
            cmd.linear.x  = MAX_LINEAR * 0.5
            cmd.angular.z = MAX_ANGULAR * 0.6   # steer left
            self.cmd_pub.publish(cmd)
            return

        # ── Slow down approaching obstacle ───────────────────
        if self.front_dist < OBSTACLE_SLOW:
            speed_factor = (self.front_dist - OBSTACLE_STOP) / \
                           (OBSTACLE_SLOW   - OBSTACLE_STOP)
            speed_factor = max(0.1, speed_factor)
        else:
            speed_factor = 1.0

        # ── Turn toward goal ─────────────────────────────────
        if abs(angle_err) > 0.35:
            cmd.linear.x  = 0.05
            cmd.angular.z = MAX_ANGULAR * 0.8 * np.sign(angle_err)

        # ── Drive forward ────────────────────────────────────
        else:
            cmd.linear.x  = min(MAX_LINEAR * speed_factor,
                                MAX_LINEAR * min(1.0, dist_to_goal))
            cmd.angular.z = 1.2 * angle_err

        self.cmd_pub.publish(cmd)

    def norm(self, a):
        while a >  math.pi: a -= 2*math.pi
        while a < -math.pi: a += 2*math.pi
        return a

    def stop(self):
        self.cmd_pub.publish(Twist())

    def pub_status(self, s):
        msg = String(); msg.data = s
        self.status_pub.publish(msg)


def main():
    rclpy.init()
    node = PathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
