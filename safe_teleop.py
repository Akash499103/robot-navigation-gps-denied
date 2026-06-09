#!/usr/bin/env python3
"""
Safe Teleop - Pendulum Fix
===========================
- Clamps max linear  to 0.15 m/s
- Clamps max angular to 0.50 rad/s
- Watchdog fires every 50ms - publishes HARD ZERO if no command received
- This kills all residual motion instantly when S is pressed
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class SafeTeleop(Node):

    def __init__(self):
        super().__init__('safe_teleop')

        self.sub = self.create_subscription(
            Twist, '/cmd_vel_raw', self.callback, 10)

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.last_cmd_time = self.get_clock().now()

        # Watchdog - publishes zero if no command in 0.15 seconds
        self.create_timer(0.05, self.watchdog)

        self.get_logger().info('==============================')
        self.get_logger().info('  Safe Teleop Active')
        self.get_logger().info('  Max linear:  0.15 m/s')
        self.get_logger().info('  Max angular: 0.50 rad/s')
        self.get_logger().info('  Pendulum fix: ON')
        self.get_logger().info('==============================')

    def callback(self, msg):
        """Receive raw teleop command, clamp it, publish safe version"""
        self.last_cmd_time = self.get_clock().now()

        safe = Twist()
        safe.linear.x  = max(-0.15, min(0.15, msg.linear.x))
        safe.angular.z = max(-0.50, min(0.50, msg.angular.z))

        # Force zero if S key pressed (teleop sends 0,0)
        if msg.linear.x == 0.0 and msg.angular.z == 0.0:
            self.pub.publish(Twist())  # hard zero
        else:
            self.pub.publish(safe)

    def watchdog(self):
        """Force complete stop if no command received recently"""
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if elapsed > 0.15:
            # No command for 150ms = force dead stop
            self.pub.publish(Twist())


def main():
    rclpy.init()
    node = SafeTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Send final stop on exit
        node.pub.publish(Twist())
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
