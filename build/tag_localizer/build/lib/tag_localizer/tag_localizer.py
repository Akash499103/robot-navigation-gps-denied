#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from ros2_aruco_interfaces.msg import ArucoMarkers

LOCATIONS = {
    0: "STAIR ENTRANCE",
    1: "LEFT ROOM DOOR",
    2: "CORRIDOR JUNCTION",
    3: "RIGHT ROOM",
    4: "BOTTOM CORRIDOR"
}

class TagLocalizer(Node):
    def __init__(self):
        super().__init__('tag_localizer')
        self.create_subscription(
            ArucoMarkers,
            '/aruco_markers',
            self.callback,
            10)
        self.get_logger().info('=== Tag Localizer Started ===')
        self.get_logger().info('Waiting for ArUco tags...')

    def callback(self, msg):
        for mid in msg.marker_ids:
            loc = LOCATIONS.get(mid, f"unknown tag {mid}")
            self.get_logger().info(
                f'====================================')
            self.get_logger().info(
                f' TAG {mid} DETECTED!')
            self.get_logger().info(
                f' ROBOT LOCATION: {loc}')
            self.get_logger().info(
                f'====================================')

def main():
    rclpy.init()
    node = TagLocalizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
