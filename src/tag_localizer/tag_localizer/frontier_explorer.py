#!/usr/bin/env python3
"""
Frontier Explorer v2 - Faster + Better unstuck logic
"""
import rclpy
from rclpy.node import Node
import numpy as np
import math, subprocess, os, time

from nav_msgs.msg      import OccupancyGrid, Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg   import LaserScan
from rclpy.qos         import QoSProfile, ReliabilityPolicy, DurabilityPolicy

MIN_FRONTIER_SIZE  = 8
ROBOT_SPEED        = 0.22    # faster
TURN_SPEED         = 0.6
GOAL_REACHED_DIST  = 0.6
STUCK_TIMEOUT      = 6.0     # quicker unstuck
OBSTACLE_DIST      = 0.30
MAP_SAVE_PATH      = "/home/cdac/robot/maps/my_map"

class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')

        map_qos = QoSProfile(depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.map_sub  = self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.cmd_pub  = self.create_publisher(Twist, '/cmd_vel', 10)

        self.map_data = None
        self.map_info = None
        self.robot_x = self.robot_y = self.robot_yaw = 0.0
        self.goal_x  = self.goal_y  = 0.0
        self.has_goal = False
        self.stuck_timer = 0.0
        self.last_x = self.last_y = 0.0
        self.min_front_dist = 999.0   # front-only obstacle check
        self.left_dist = self.right_dist = 999.0
        self.visited_goals = []
        self.done = False
        self.backup_counter = 0

        self.create_timer(0.1, self.loop)
        self.get_logger().info('Frontier Explorer v2 Started!')

    def map_cb(self, msg):
        self.map_data = np.array(msg.data).reshape(msg.info.height, msg.info.width)
        self.map_info = msg.info

    def odom_cb(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.robot_yaw = math.atan2(
            2*(q.w*q.z + q.x*q.y),
            1 - 2*(q.y*q.y + q.z*q.z))

    def scan_cb(self, msg):
        ranges = msg.ranges
        n = len(ranges)
        if n == 0:
            return
        # Front sector: middle 60 degrees
        front_idx = list(range(n//2 - n//6, n//2 + n//6))
        left_idx  = list(range(n//4, n//2))
        right_idx = list(range(n//2, 3*n//4))

        def safe_min(idxs):
            vals = [ranges[i] for i in idxs
                    if 0 < i < n and not math.isinf(ranges[i])
                    and not math.isnan(ranges[i])]
            return min(vals) if vals else 999.0

        self.min_front_dist = safe_min(front_idx)
        self.left_dist      = safe_min(left_idx)
        self.right_dist     = safe_min(right_idx)

    def loop(self):
        if self.done or self.map_data is None:
            return

        # Backup counter - finishing backup move
        if self.backup_counter > 0:
            cmd = Twist()
            cmd.linear.x = -0.12
            self.cmd_pub.publish(cmd)
            self.backup_counter -= 1
            return

        # Front obstacle - avoid it
        if self.min_front_dist < OBSTACLE_DIST:
            self.stop()
            # Turn away from obstacle toward open side
            cmd = Twist()
            cmd.angular.z = TURN_SPEED if self.left_dist > self.right_dist else -TURN_SPEED
            self.cmd_pub.publish(cmd)
            self.has_goal = False
            return

        # Check if reached goal
        if self.has_goal:
            dist = math.hypot(self.robot_x - self.goal_x, self.robot_y - self.goal_y)
            moved = math.hypot(self.robot_x - self.last_x, self.robot_y - self.last_y)

            if moved < 0.015:
                self.stuck_timer += 0.1
            else:
                self.stuck_timer = 0.0
                self.last_x = self.robot_x
                self.last_y = self.robot_y

            if dist < GOAL_REACHED_DIST:
                self.get_logger().info(f'Reached ({self.goal_x:.2f},{self.goal_y:.2f})')
                self.has_goal = False
                self.stop()
                return

            if self.stuck_timer > STUCK_TIMEOUT:
                self.get_logger().warn('Stuck! Backing up and finding new frontier...')
                self.visited_goals.append((self.goal_x, self.goal_y))
                self.has_goal = False
                self.stuck_timer = 0.0
                self.backup_counter = 20  # 2 seconds backup
                return

            self.drive_to(self.goal_x, self.goal_y)
            return

        # Find new frontier
        frontier = self.find_frontier()
        if frontier is None:
            self.get_logger().info('=== EXPLORATION COMPLETE - SAVING MAP ===')
            self.stop()
            self.done = True
            self.save_map()
            return

        self.goal_x, self.goal_y = frontier
        self.has_goal   = True
        self.stuck_timer = 0.0
        self.last_x = self.robot_x
        self.last_y = self.robot_y
        self.get_logger().info(f'New goal: ({self.goal_x:.2f},{self.goal_y:.2f})')

    def find_frontier(self):
        grid     = self.map_data
        info     = self.map_info
        h, w     = grid.shape
        res      = info.resolution
        ox, oy   = info.origin.position.x, info.origin.position.y

        # Vectorized frontier detection using numpy
        free     = (grid == 0)
        unknown  = (grid == -1)

        # Shift unknown in all 4 directions and OR together
        adj_unknown = (
            np.roll(unknown,  1, axis=0) | np.roll(unknown, -1, axis=0) |
            np.roll(unknown,  1, axis=1) | np.roll(unknown, -1, axis=1)
        )
        frontier_mask = free & adj_unknown
        frontier_ys, frontier_xs = np.where(frontier_mask)

        if len(frontier_xs) == 0:
            return None

        # Robot in grid coords
        rgx = int((self.robot_x - ox) / res)
        rgy = int((self.robot_y - oy) / res)

        # Simple clustering by proximity - find closest cluster centroid
        # Use grid subsampling for speed
        step = 3
        pts  = list(zip(frontier_xs[::step], frontier_ys[::step]))

        if not pts:
            return None

        visited_set = set()
        clusters    = []
        for pt in pts:
            if pt in visited_set:
                continue
            cluster = [pt]
            visited_set.add(pt)
            for pt2 in pts:
                if pt2 not in visited_set:
                    if abs(pt2[0]-pt[0]) < 10 and abs(pt2[1]-pt[1]) < 10:
                        cluster.append(pt2)
                        visited_set.add(pt2)
            if len(cluster) >= MIN_FRONTIER_SIZE // step:
                clusters.append(cluster)

        if not clusters:
            return None

        best_dist = float('inf')
        best      = None

        for cluster in clusters:
            cx = sum(p[0] for p in cluster) / len(cluster)
            cy = sum(p[1] for p in cluster) / len(cluster)
            wx = cx * res + ox
            wy = cy * res + oy

            already = any(math.hypot(wx-vx, wy-vy) < 1.0
                         for vx, vy in self.visited_goals)
            if already:
                continue

            dist = math.hypot(cx - rgx, cy - rgy)
            if dist < best_dist:
                best_dist = dist
                best      = (wx, wy)

        return best

    def drive_to(self, gx, gy):
        angle_err = math.atan2(gy - self.robot_y, gx - self.robot_x) - self.robot_yaw
        while angle_err >  math.pi: angle_err -= 2*math.pi
        while angle_err < -math.pi: angle_err += 2*math.pi

        cmd = Twist()
        if abs(angle_err) > 0.35:
            cmd.angular.z = TURN_SPEED * np.sign(angle_err)
            cmd.linear.x  = 0.05  # creep forward while turning
        else:
            cmd.linear.x  = ROBOT_SPEED
            cmd.angular.z = 1.2 * angle_err
        self.cmd_pub.publish(cmd)

    def stop(self):
        self.cmd_pub.publish(Twist())

    def save_map(self):
        os.makedirs(os.path.dirname(MAP_SAVE_PATH), exist_ok=True)
        self.get_logger().info('Saving map...')
        try:
            r = subprocess.run([
                'ros2','run','nav2_map_server','map_saver_cli',
                '-f', MAP_SAVE_PATH,
                '--ros-args','-p','save_map_timeout:=10.0'
            ], capture_output=True, text=True, timeout=30)
            if r.returncode == 0:
                self.get_logger().info('MAP SAVED! -> ' + MAP_SAVE_PATH)
            else:
                self.get_logger().error('Save failed: ' + r.stderr)
        except Exception as e:
            self.get_logger().error(str(e))

def main():
    rclpy.init()
    rclpy.spin(FrontierExplorer())

if __name__ == '__main__':
    main()
