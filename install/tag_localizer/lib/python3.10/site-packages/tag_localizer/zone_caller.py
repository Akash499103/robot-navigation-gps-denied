#!/usr/bin/env python3
"""
Zone Caller - Fixed Input Handling
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry
import math
import threading
import time
import sys

ZONES = {
    "1": ("near_stair",      "Near Stair",       5.00,   3.25),
    "2": ("kalpana_room",    "Kalpana Mam Room", -7.00,  12.75),
    "3": ("conference_room", "Conference Room",   0.50,  -4.00),
    "4": ("right_corridor",  "Right Corridor",   12.00,   3.50),
    "5": ("left_corridor",   "Left Corridor",    -8.50,   3.75),
    "6": ("central_open",    "Central Open",      0.00,   0.00),
    "7": ("top_left",        "Top Left",         -7.00,  11.00),
    "8": ("bottom_left",     "Bottom Left",      -7.00,  -7.00),
    "9": ("bottom_right",    "Bottom Right",      5.00,  -7.00),
    "0": ("far_right",       "Far Right",        13.00,   0.00),
}


class ZoneCaller(Node):
    def __init__(self):
        super().__init__('zone_caller')
        self.goal_pub = self.create_publisher(String, '/goal_zone', 10)
        self.create_subscription(String,   '/planner_status', self.planner_cb, 10)
        self.create_subscription(String,   '/dwa_status',     self.dwa_cb,     10)
        self.create_subscription(Odometry, '/odom',           self.odom_cb,    10)
        self.robot_x      = 0.0
        self.robot_y      = 0.0
        self.last_status  = "IDLE"
        self.goal_reached = False
        self.current_goal = None
        self.get_logger().info('Zone Caller ready!')

    def planner_cb(self, msg):
        s = msg.data
        if s.startswith("PATH_FOUND"):
            parts = s.split(":")
            print(f"\n  ✓ Path found to [{parts[1] if len(parts)>1 else '?'}]"
                  f" — {parts[2] if len(parts)>2 else '?'} waypoints")
            print("  Robot moving...\n")
        elif s.startswith("NO_PATH"):
            print(f"\n  ✗ No path found! Try a closer zone.\n")
        elif s.startswith("ERROR"):
            print(f"\n  ✗ Error: {s}\n")

    def dwa_cb(self, msg):
        self.last_status = msg.data
        if msg.data == "GOAL_REACHED":
            self.goal_reached = True
            print(f"\n{'='*50}")
            print(f"  ✓ ARRIVED AT: {self.current_goal}")
            print(f"  Position: ({self.robot_x:.2f}, {self.robot_y:.2f})")
            print(f"{'='*50}\n")
        elif msg.data.startswith("EMERGENCY_STOP"):
            dist = msg.data.split(":")[1] if ":" in msg.data else "?"
            print(f"\n  ⚠ Obstacle at {dist}m — avoiding...", end='', flush=True)
        elif msg.data.startswith("AVOIDING"):
            print(".", end='', flush=True)

    def odom_cb(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    def send_goal(self, zone_name):
        msg = String()
        msg.data = zone_name
        self.goal_pub.publish(msg)
        self.current_goal = zone_name
        self.goal_reached = False


def print_menu(node):
    print("\n" + "="*50)
    print("   GPS-DENIED NAVIGATION SYSTEM")
    print("="*50)
    for key, (name, label, x, y) in ZONES.items():
        print(f"  [{key}]  {label:<20} ({x:>6.2f}, {y:>6.2f})")
    print("  [q]  Quit")
    print("="*50)
    print(f"  Robot at: ({node.robot_x:.2f}, {node.robot_y:.2f})")
    print(f"  Status:   {node.last_status}")
    print()


def main():
    rclpy.init()
    node = ZoneCaller()

    # Spin in background thread
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    time.sleep(1.0)

    print("\n" + "="*50)
    print("  GPS-Denied Navigation System Ready!")
    print("  Make sure astar_planner and dwa_controller are running")
    print("="*50)

    while rclpy.ok():
        print_menu(node)
        try:
            choice = input("  Enter number [0-9] or q: ").strip()
        except (KeyboardInterrupt, EOFError):
            print("\n  Exiting...")
            break

        if choice.lower() == 'q':
            print("  Goodbye!")
            break

        if choice not in ZONES:
            print(f"\n  ✗ Invalid choice '{choice}' — enter a number 0-9 or q")
            continue

        zone_name, label, x, y = ZONES[choice]
        print(f"\n  → Sending robot to: {label} ({x}, {y})")
        node.send_goal(zone_name)

        # Wait for arrival
        print("  Waiting for robot... (Ctrl+C to cancel)\n")
        try:
            start   = time.time()
            timeout = 180
            while not node.goal_reached and rclpy.ok():
                time.sleep(0.5)
                elapsed = time.time() - start
                print(f"\r  Pos:({node.robot_x:.2f},{node.robot_y:.2f})"
                      f" Status:{node.last_status} Time:{elapsed:.0f}s    ",
                      end='', flush=True)
                if elapsed > timeout:
                    print(f"\n  Timeout after {timeout}s")
                    break
        except KeyboardInterrupt:
            print("\n  Cancelled — choose new zone")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
