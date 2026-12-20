#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import sys

class OdomTester(Node):
    def __init__(self, target_distance=1.0):
        super().__init__("odom_tester")
        self.publisher_ = self.create_publisher(Twist, "/hiwonder1_/cmd_vel", 10)
        self.subscription = self.create_subscription(
            Odometry,
            "/hiwonder1_/odom",
            self.odom_callback,
            10)
        
        self.target_distance = target_distance
        self.start_x = None
        self.start_y = None
        self.moved_distance = 0.0
        self.done = False

        self.get_logger().info(f"Starting test: Will drive forward until odometry reports {self.target_distance} meters.")

    def odom_callback(self, msg):
        if self.done:
            return

        current_x = msg.pose.pose.position.x
        current_y = msg.pose.pose.position.y

        if self.start_x is None:
            self.start_x = current_x
            self.start_y = current_y
            self.get_logger().info("Recorded starting position. Driving forward...")

        self.moved_distance = math.sqrt((current_x - self.start_x)**2 + (current_y - self.start_y)**2)
        
        twist = Twist()
        if self.moved_distance < self.target_distance:
            twist.linear.x = 0.15 # Slow and steady speed (0.15 m/s)
            self.publisher_.publish(twist)
            self.get_logger().info(f"Moved: {self.moved_distance:.3f} / {self.target_distance} m", throttle_duration_sec=0.5)
        else:
            twist.linear.x = 0.0
            self.publisher_.publish(twist)
            self.get_logger().info("=======================================")
            self.get_logger().info(f"STOPPING! Odometry reports {self.moved_distance:.3f} meters traveled.")
            self.get_logger().info("Please measure the PHYSICAL distance on the floor now!")
            self.get_logger().info("=======================================")
            self.done = True
            sys.exit(0)

def main(args=None):
    rclpy.init(args=args)
    target = 1.2
    if len(sys.argv) > 1:
        target = float(sys.argv[1])
    
    odom_tester = OdomTester(target_distance=target)
    
    try:
        rclpy.spin(odom_tester)
    except Exception:
        pass
    finally:
        # Force stop
        twist = Twist()
        odom_tester.publisher_.publish(twist)
        odom_tester.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
EOF
chmod +x /home/ros2_hiwonder/drive_1m.py
