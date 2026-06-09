#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener, TransformException
import math
import time


class PathFollower(Node):

    def __init__(self):
        super().__init__('path_follower')
        self.get_logger().info("Path follower started")

        self.path = []
        self.current_index = 0

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(Path, '/astar_path', self.path_callback, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.timer = self.create_timer(0.1, self.follow_path)

    def path_callback(self, msg):
        self.path = msg.poses
        self.get_logger().info(f"Received path with {len(self.path)} points")
        self.current_index = 0
        self.get_logger().info(f"Received path with {len(self.path)} points")

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_footprint',
                rclpy.time.Time())
            x = t.transform.translation.x
            y = t.transform.translation.y
            q = t.transform.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            )
            
            return x, y, yaw
        except TransformException:
            return None

    def follow_path(self):
        if not self.path or self.current_index >= len(self.path):
            return

        pose = self.get_robot_pose()
        if pose is None:
            return

        rx, ry, ryaw = pose

        target = self.path[self.current_index].pose.position
        tx, ty = target.x, target.y

        dx = tx - rx
        dy = ty - ry
        dist = math.sqrt(dx**2 + dy**2)
        goal_angle = math.atan2(dy, dx)
        angle_error = goal_angle - ryaw
        angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))

        angle = math.atan2(dy, dx)

        twist = Twist()

        if dist > 0.2:
            angular_speed = max(min(1.0 * angle_error, 0.5), -0.5)
            angle_error = angle
            if abs(angle_error) > 0.2:
                twist.linear.x = 0.0
                twist.angular.z = angle_error
            else:
                twist.linear.x = 0.15
                twist.angular.z = 0.5 * angle_error
        else:
            self.current_index += 1

        self.cmd_pub.publish(twist)


def main():
    rclpy.init()
    node = PathFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
