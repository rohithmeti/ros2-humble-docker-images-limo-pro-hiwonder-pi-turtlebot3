#!/usr/bin/env python3
import sys
import os
import time

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
except ImportError:
    os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    if os.path.exists("/home/ros2_hiwonder/cyclonedds_hiwonder.xml"):
        os.environ["CYCLONEDDS_URI"] = "file:///home/ros2_hiwonder/cyclonedds_hiwonder.xml"
    os.environ["ROS_DOMAIN_ID"] = "0"
    cmd = "source /opt/ros/humble/setup.bash && source /home/ros2_hiwonder/install/setup.bash 2>/dev/null || true && exec python3 " + " ".join(sys.argv)
    os.execv("/bin/bash", ["bash", "-c", cmd])

class MecanumTester(Node):
    def __init__(self, ns="hiwonder2"): 
        super().__init__("mecanum_drive_tester")
        self.cmd_pub = self.create_publisher(Twist, f"/{ns}/cmd_vel", 10)
        self.odom_sub = self.create_subscription(Odometry, f"/{ns}/odom", self.odom_cb, 10)
        self.last_odom = None

    def odom_cb(self, msg):
        self.last_odom = msg

    def stop(self):
        t = Twist()
        for _ in range(5):
            self.cmd_pub.publish(t)
            time.sleep(0.05)

    def drive(self, vx=0.0, vy=0.0, wz=0.0, duration=1.0, desc=""): 
        print(f"\n--> Testing: {desc} (vx={vx}, vy={vy}, wz={wz}) for {duration}s")
        t = Twist()
        t.linear.x = float(vx)
        t.linear.y = float(vy)
        t.angular.z = float(wz)
        start = time.time()
        while time.time() - start < duration:
            self.cmd_pub.publish(t)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)
        self.stop()
        time.sleep(0.5)
        rclpy.spin_once(self, timeout_sec=0.1)
        if self.last_odom:
            pos = self.last_odom.pose.pose.position
            print(f"    Current Odometry: x={pos.x:.3f} m, y={pos.y:.3f} m")

def main():
    rclpy.init()
    tester = MecanumTester()
    print("Mecanum Drive Test Ready.")
    print("NOTE: Make sure wheels are free or robot is placed on the floor.")
    tester.drive(vx=0.15, vy=0.0, wz=0.0, duration=1.0, desc="Forward Motion")
    tester.drive(vx=-0.15, vy=0.0, wz=0.0, duration=1.0, desc="Backward Motion")
    tester.drive(vx=0.0, vy=0.15, wz=0.0, duration=1.0, desc="Lateral Strafe LEFT (Mecanum)")
    tester.drive(vx=0.0, vy=-0.15, wz=0.0, duration=1.0, desc="Lateral Strafe RIGHT (Mecanum)")
    tester.drive(vx=0.0, vy=0.0, wz=0.4, duration=1.0, desc="In-Place Rotation")
    tester.stop()
    rclpy.shutdown()
    print("\nMecanum drive test complete!")

if __name__ == "__main__":
    main()
