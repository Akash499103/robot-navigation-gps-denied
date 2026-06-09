#!/usr/bin/env python3
"""
A* Path Planner Node
=====================
- Loads the saved map (my_map.pgm + my_map.yaml)
- Receives a goal zone name via /goal_zone topic
- Runs A* algorithm on the occupancy grid
- Publishes waypoints to /astar_path topic
"""

import rclpy
from rclpy.node import Node
import numpy as np
import math
import heapq
import yaml
from PIL import Image
from scipy.ndimage import binary_dilation

from nav_msgs.msg      import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg      import String
from nav_msgs.msg      import Odometry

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

MAP_YAML       = "/home/cdac/robot/maps/my_map.yaml"
MAP_PGM        = "/home/cdac/robot/maps/my_map.pgm"
INFLATION_RADIUS = 2


class AStarPlanner(Node):

    def __init__(self):
        super().__init__('astar_planner')

        self.grid       = None
        self.inflated   = None
        self.resolution = 0.05
        self.origin_x   = -9.47
        self.origin_y   = -10.7
        self.map_height = 0
        self.map_width  = 0
        self.robot_x    = 0.0
        self.robot_y    = 0.0

        self.load_map()

        self.create_subscription(String,   '/goal_zone', self.goal_callback, 10)
        self.create_subscription(Odometry, '/odom',      self.odom_callback, 10)

        self.path_pub   = self.create_publisher(Path,   '/astar_path',      10)
        self.status_pub = self.create_publisher(String, '/planner_status',  10)

        self.get_logger().info('=' * 50)
        self.get_logger().info('  A* Path Planner Ready')
        self.get_logger().info(f'  Map: {self.map_width}x{self.map_height} px')
        self.get_logger().info(f'  Resolution: {self.resolution}m/px')
        self.get_logger().info(f'  Origin: ({self.origin_x}, {self.origin_y})')
        self.get_logger().info('  Available zones:')
        for z in ZONES:
            self.get_logger().info(f'    - {z}')
        self.get_logger().info('  Waiting for /goal_zone ...')
        self.get_logger().info('=' * 50)

    def load_map(self):
        try:
            with open(MAP_YAML, 'r') as f:
                meta = yaml.safe_load(f)
            self.resolution = meta['resolution']
            self.origin_x   = meta['origin'][0]
            self.origin_y   = meta['origin'][1]

            raw = np.array(Image.open(MAP_PGM).convert('L'))
            self.map_height, self.map_width = raw.shape

            self.grid = np.zeros_like(raw, dtype=np.int8)
            self.grid[raw == 255] = 0    # free
            self.grid[raw == 205] = -1   # unknown
            self.grid[raw <  100] = 100  # occupied

            walls = (self.grid >= 50)
            self.inflated = binary_dilation(walls, iterations=INFLATION_RADIUS)
            self.get_logger().info(f'Map loaded from file: {MAP_PGM}')

        except Exception as e:
            self.get_logger().error(f'Map load failed: {e}')

    def world_to_grid(self, wx, wy):
        gx = int((wx - self.origin_x) / self.resolution)
        gy = self.map_height - 1 - int((wy - self.origin_y) / self.resolution)
        return gx, gy

    def grid_to_world(self, gx, gy):
        wx = gx * self.resolution + self.origin_x
        wy = (self.map_height - 1 - gy) * self.resolution + self.origin_y
        return wx, wy

    def is_valid(self, gx, gy):
        if gx < 0 or gx >= self.map_width:  return False
        if gy < 0 or gy >= self.map_height: return False
        return not self.inflated[gy, gx]

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    def goal_callback(self, msg):
        zone = msg.data.strip().lower().replace(' ', '_')
        if zone not in ZONES:
            self.get_logger().error(f'Unknown zone: {zone}')
            self.get_logger().info(f'Available: {list(ZONES.keys())}')
            return
        gx, gy = ZONES[zone]
        self.get_logger().info(f'Goal: {zone} -> ({gx}, {gy})')
        path = self.plan(self.robot_x, self.robot_y, gx, gy, zone)
        if path:
            self.publish_path(path)
            s = String(); s.data = f'PATH_FOUND:{zone}:{len(path)}'
            self.status_pub.publish(s)
        else:
            s = String(); s.data = f'NO_PATH:{zone}'
            self.status_pub.publish(s)

    def plan(self, sx, sy, gx, gy, zone):
        if self.grid is None:
            self.get_logger().error('No map!')
            return None

        sgx, sgy = self.world_to_grid(sx, sy)
        ggx, ggy = self.world_to_grid(gx, gy)

        if not self.is_valid(sgx, sgy):
            sgx, sgy = self.find_nearest_free(sgx, sgy)
        if not self.is_valid(ggx, ggy):
            ggx, ggy = self.find_nearest_free(ggx, ggy)
        if sgx is None or ggx is None:
            self.get_logger().error('Start or goal in obstacle!')
            return None

        self.get_logger().info(f'A* grid: ({sgx},{sgy}) -> ({ggx},{ggy})')

        open_set = []
        heapq.heappush(open_set, (0, 0, sgx, sgy))
        came_from = {}
        g_score   = {(sgx, sgy): 0}

        moves = [
            ( 1, 0,1.0),(-1, 0,1.0),( 0, 1,1.0),( 0,-1,1.0),
            ( 1, 1,1.414),(-1, 1,1.414),( 1,-1,1.414),(-1,-1,1.414),
        ]

        iters = 0
        while open_set and iters < 500000:
            iters += 1
            _, g, cx, cy = heapq.heappop(open_set)

            if cx == ggx and cy == ggy:
                path = []
                node = (cx, cy)
                while node in came_from:
                    path.append(node)
                    node = came_from[node]
                path.append((sgx, sgy))
                path.reverse()
                wpath = [self.grid_to_world(p[0], p[1]) for p in path]
                wpath = self.smooth_path(wpath)
                self.get_logger().info(
                    f'Path found! {len(wpath)} waypoints in {iters} iters')
                return wpath

            cg = g_score.get((cx, cy), float('inf'))
            for dx, dy, cost in moves:
                nx, ny = cx+dx, cy+dy
                if not self.is_valid(nx, ny):
                    continue
                ng = cg + cost
                if ng < g_score.get((nx, ny), float('inf')):
                    g_score[(nx, ny)] = ng
                    f = ng + math.hypot(nx-ggx, ny-ggy)
                    heapq.heappush(open_set, (f, ng, nx, ny))
                    came_from[(nx, ny)] = (cx, cy)

        self.get_logger().error(f'No path found to {zone}!')
        return None

    def find_nearest_free(self, gx, gy, r=20):
        for radius in range(1, r):
            for dx in range(-radius, radius+1):
                for dy in range(-radius, radius+1):
                    if self.is_valid(gx+dx, gy+dy):
                        return gx+dx, gy+dy
        return None, None

    def smooth_path(self, path, min_dist=0.5):
        if len(path) <= 2:
            return path
        out = [path[0]]
        for i in range(1, len(path)-1):
            prev, curr, nxt = out[-1], path[i], path[i+1]
            dist = math.hypot(curr[0]-prev[0], curr[1]-prev[1])
            v1   = (curr[0]-prev[0], curr[1]-prev[1])
            v2   = (nxt[0]-curr[0],  nxt[1]-curr[1])
            dot  = v1[0]*v2[0] + v1[1]*v2[1]
            mag  = math.hypot(*v1) * math.hypot(*v2)
            ang  = math.acos(max(-1, min(1, dot/mag))) if mag > 0 else 0
            if dist >= min_dist or ang > 0.3:
                out.append(curr)
        out.append(path[-1])
        return out

    def publish_path(self, path):
        msg = Path()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for wx, wy in path:
            p = PoseStamped()
            p.header.frame_id    = 'map'
            p.header.stamp       = self.get_clock().now().to_msg()
            p.pose.position.x    = wx
            p.pose.position.y    = wy
            p.pose.orientation.w = 1.0
            msg.poses.append(p)
        self.path_pub.publish(msg)
        self.get_logger().info(f'Published {len(path)} waypoints to /astar_path')


def main():
    rclpy.init()
    node = AStarPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
