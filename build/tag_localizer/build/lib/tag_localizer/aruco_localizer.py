#!/usr/bin/env python3
"""
ArUco Localizer v3 - Final positions
=====================================
Tag 0 - left_corridor:   wall_4  south face  (-8.50,  3.25) facing south
Tag 1 - near_stair:      wall_17a south face  ( 5.00,  3.25) facing south
Tag 2 - kalpana_room:    wall_7  east face    (-7.00, 11.20) facing east (door side)
Tag 3 - conference_room: wall_15 east face    ( 0.50, -2.80) facing east (door gap)
Tag 4 - right_corridor:  wall_25 west face    (12.00,  3.50) facing west
"""

import rclpy
from rclpy.node import Node
import math
from ros2_aruco_interfaces.msg import ArucoMarkers
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String

MARKER_WORLD_POSES = {
    0: {"x": -8.50, "y":  3.25, "yaw": -1.5708, "zone": "LEFT CORRIDOR"},
    1: {"x":  5.00, "y":  3.25, "yaw": -1.5708, "zone": "NEAR STAIR"},
    2: {"x": -7.00, "y": 11.20, "yaw":  0.0,    "zone": "KALPANA MAM ROOM"},
    3: {"x":  0.50, "y": -2.80, "yaw":  0.0,    "zone": "CONFERENCE ROOM"},
    4: {"x": 12.00, "y":  3.50, "yaw":  3.1416, "zone": "RIGHT CORRIDOR"},
}

SMOOTHING_FRAMES = 4
MAX_DETECT_DIST  = 2.5
MIN_DETECT_DIST  = 0.15


class ArucoLocalizer(Node):

    def __init__(self):
        super().__init__('aruco_localizer')
        self.sub = self.create_subscription(
            ArucoMarkers, '/aruco_markers', self.marker_cb, 10)
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.zone_pub = self.create_publisher(
            String, '/detected_zone', 10)
        self.pose_buffer    = []
        self.last_marker_id = None
        self.total_fixes    = 0

        self.get_logger().info('=' * 55)
        self.get_logger().info('  ArUco Localizer - ACTIVE')
        for mid, info in MARKER_WORLD_POSES.items():
            self.get_logger().info(
                f'    Tag {mid}: {info["zone"]:<22}'
                f'({info["x"]:>7.2f}, {info["y"]:>6.2f})')
        self.get_logger().info('=' * 55)

    def marker_cb(self, msg):
        if not msg.marker_ids:
            return
        for i, marker_id in enumerate(msg.marker_ids):
            if marker_id not in MARKER_WORLD_POSES:
                continue
            cam_pose = msg.poses[i]
            dist = math.sqrt(cam_pose.position.x**2 +
                             cam_pose.position.y**2 +
                             cam_pose.position.z**2)
            if dist > MAX_DETECT_DIST or dist < MIN_DETECT_DIST:
                continue
            pose = self.compute_pose(marker_id, cam_pose, dist)
            if pose is None:
                continue
            self.pose_buffer.append((marker_id, pose))
            if len(self.pose_buffer) > SMOOTHING_FRAMES:
                self.pose_buffer.pop(0)
            if len(self.pose_buffer) >= SMOOTHING_FRAMES:
                self.publish_pose()

    def compute_pose(self, marker_id, cam_pose, dist):
        info = MARKER_WORLD_POSES[marker_id]
        mx, my, myaw = info["x"], info["y"], info["yaw"]
        dist_fwd  = cam_pose.position.z
        dist_side = cam_pose.position.x
        mfx = math.cos(myaw)
        mfy = math.sin(myaw)
        robot_x   = mx - dist_fwd * mfx - dist_side * mfy
        robot_y   = my - dist_fwd * mfy + dist_side * mfx
        robot_yaw = myaw + math.pi + math.atan2(dist_side, dist_fwd)
        while robot_yaw >  math.pi: robot_yaw -= 2*math.pi
        while robot_yaw < -math.pi: robot_yaw += 2*math.pi
        return {"x": robot_x, "y": robot_y, "yaw": robot_yaw,
                "zone": info["zone"], "dist": dist}

    def publish_pose(self):
        latest_id = self.pose_buffer[-1][0]
        same = [p for mid, p in self.pose_buffer if mid == latest_id]
        if not same:
            return
        avg_x   = sum(p["x"]   for p in same) / len(same)
        avg_y   = sum(p["y"]   for p in same) / len(same)
        avg_yaw = sum(p["yaw"] for p in same) / len(same)
        zone    = same[-1]["zone"]
        dist    = same[-1]["dist"]

        msg = PoseWithCovarianceStamped()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x    = avg_x
        msg.pose.pose.position.y    = avg_y
        msg.pose.pose.position.z    = 0.0
        msg.pose.pose.orientation.z = math.sin(avg_yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(avg_yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = 0.05; cov[7] = 0.05; cov[35] = 0.08
        msg.pose.covariance = cov
        self.pose_pub.publish(msg)

        zone_msg = String()
        zone_msg.data = zone
        self.zone_pub.publish(zone_msg)

        self.total_fixes += 1
        if latest_id != self.last_marker_id or self.total_fixes % 10 == 0:
            self.last_marker_id = latest_id
            self.get_logger().info('=' * 55)
            self.get_logger().info(f'  TAG {latest_id} - {zone}')
            self.get_logger().info(f'  Robot: X={avg_x:.3f} Y={avg_y:.3f} '
                                   f'Yaw={math.degrees(avg_yaw):.1f}°')
            self.get_logger().info(f'  Dist to marker: {dist:.2f}m')
            self.get_logger().info(f'  Fix #{self.total_fixes} → /initialpose')
            self.get_logger().info('=' * 55)


def main():
    rclpy.init()
    node = ArucoLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
