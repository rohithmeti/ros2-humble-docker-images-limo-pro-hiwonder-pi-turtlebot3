#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
import time
import threading

class AutoTester(Node):
    def __init__(self):
        super().__init__('auto_tester')
        self.pub = self.create_publisher(Twist, '/hiwonder1_/cmd_vel', 10)
        self.sub_odom = self.create_subscription(Odometry, '/hiwonder1_/odom_raw', self.odom_cb, 10)
        self.sub_imu = self.create_subscription(Imu, '/hiwonder1_/imu', self.imu_cb, 10)
        
        self.imu_z = 0.0
        self.odom_z = 0.0

    def odom_cb(self, msg):
        self.odom_z = msg.twist.twist.angular.z

    def imu_cb(self, msg):
        self.imu_z = msg.angular_velocity.z

def run_test():
    rclpy.init()
    node = AutoTester()
    
    # Spin up a thread to run ros callbacks
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    
    print("--- STARTING LEFT TURN (CCW) TEST ---")
    tw = Twist()
    tw.angular.z = 0.5
    for _ in range(10):
        node.pub.publish(tw)
        time.sleep(0.2)
        
    print(f"LEFT TURN RESULT -> COMMAND: {tw.angular.z}, ODOM: {node.odom_z:.3f}, IMU: {node.imu_z:.3f}")
    
    print("Stopping...")
    tw.angular.z = 0.0
    for _ in range(5):
        node.pub.publish(tw)
        time.sleep(0.1)
    time.sleep(1.0)
    
    print("--- STARTING RIGHT TURN (CW) TEST ---")
    tw.angular.z = -0.5
    for _ in range(10):
        node.pub.publish(tw)
        time.sleep(0.2)
        
    print(f"RIGHT TURN RESULT -> COMMAND: {tw.angular.z}, ODOM: {node.odom_z:.3f}, IMU: {node.imu_z:.3f}")
    
    print("Stopping...")
    tw.angular.z = 0.0
    for _ in range(5):
        node.pub.publish(tw)
        time.sleep(0.1)
    
    rclpy.shutdown()

if __name__ == '__main__':
    run_test()
