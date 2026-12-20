#!/usr/bin/env python3
import sys, os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped

class RvizBridge(Node):
    def __init__(self):
        super().__init__("rviz_topic_bridge")
        
        # Transient Local QoS for Map
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST
        )
        
        # Best Effort / Volatile for Scan
        scan_qos = QoSProfile(
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST
        )

        # Standard Reliable QoS for Poses
        pose_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        # 1. Map bridge: /hiwonder2/map -> /map
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", map_qos)
        self.map_sub = self.create_subscription(OccupancyGrid, "/hiwonder2/map", self.map_cb, map_qos)

        # 2. Scan bridge: /hiwonder2/scan -> /scan
        self.scan_pub = self.create_publisher(LaserScan, "/scan", scan_qos)
        self.scan_sub = self.create_subscription(LaserScan, "/hiwonder2/scan", self.scan_cb, scan_qos)

        # 3. Initial Pose bridge: /initialpose -> /hiwonder2/initialpose
        self.initpose_pub = self.create_publisher(PoseWithCovarianceStamped, "/hiwonder2/initialpose", pose_qos)
        self.initpose_sub = self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.initpose_cb, pose_qos)

        # 4. Goal Pose bridge: /goal_pose -> /hiwonder2/goal_pose
        self.goal_pub = self.create_publisher(PoseStamped, "/hiwonder2/goal_pose", pose_qos)
        self.goal_sub = self.create_subscription(PoseStamped, "/goal_pose", self.goal_cb, pose_qos)

        self.get_logger().info("RViz Bridge Active: Bridging /map, /scan, /initialpose, and /goal_pose to /hiwonder2/ namespace!")

    def map_cb(self, msg):
        self.map_pub.publish(msg)

    def scan_cb(self, msg):
        self.scan_pub.publish(msg)

    def initpose_cb(self, msg):
        self.get_logger().info("Relayed 2D Pose Estimate to /hiwonder2/initialpose")
        self.initpose_pub.publish(msg)

    def goal_cb(self, msg):
        self.get_logger().info(f"Relayed 2D Nav Goal to /hiwonder2/goal_pose: ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})")
        self.goal_pub.publish(msg)

def main():
    rclpy.init()
    node = RvizBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
