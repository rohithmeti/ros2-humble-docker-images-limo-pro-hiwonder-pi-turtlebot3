#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import sys

def get_yaw(q):
    siny_cosp = 2 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

class AngularOdomTester(Node):
    def __init__(self, direction=1):
        super().__init__("angular_odom_tester")
        self.publisher_ = self.create_publisher(Twist, "/hiwonder1_/cmd_vel", 10)
        self.subscription = self.create_subscription(Odometry, "/hiwonder1_/odom", self.odom_callback, 10)
        
        self.direction = direction
        self.target_angle = 2 * math.pi
        self.accumulated_yaw = 0.0
        self.last_yaw = None
        self.done = False

        dir_str = "Counter-Clockwise (Left)" if direction > 0 else "Clockwise (Right)"
        self.get_logger().info(f"Starting test: Spinning 360 degrees {dir_str}.")

    def odom_callback(self, msg):
        if self.done:
            return

        current_yaw = get_yaw(msg.pose.pose.orientation)

        if self.last_yaw is None:
            self.last_yaw = current_yaw
            self.get_logger().info("Recorded starting angle. Spinning...")
            return

        delta = current_yaw - self.last_yaw
        delta = (delta + math.pi) % (2 * math.pi) - math.pi
        
        self.accumulated_yaw += abs(delta)
        self.last_yaw = current_yaw
        
        twist = Twist()
        if self.accumulated_yaw < self.target_angle:
            twist.angular.z = 0.4 * self.direction
            self.publisher_.publish(twist)
            deg_moved = math.degrees(self.accumulated_yaw)
            self.get_logger().info(f"Rotated: {deg_moved:.1f} / 360.0 degrees", throttle_duration_sec=0.5)
        else:
            twist.angular.z = 0.0
            self.publisher_.publish(twist)
            self.get_logger().info("=======================================")
            self.get_logger().info("STOPPING! Odometry reports exactly 360 degrees rotation.")
            self.get_logger().info("Check the physical robot: Is it facing the EXACT SAME direction as when it started?")
            self.get_logger().info("=======================================")
            self.done = True
            sys.exit(0)

def main(args=None):
    rclpy.init(args=args)
    direction = 1
    if len(sys.argv) > 1:
        if sys.argv[1].lower() in ['right', 'cw', '-1']:
            direction = -1
            
    tester = AngularOdomTester(direction=direction)
    try:
        rclpy.spin(tester)
    except Exception:
        pass
    finally:
        twist = Twist()
        tester.publisher_.publish(twist)
        tester.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
