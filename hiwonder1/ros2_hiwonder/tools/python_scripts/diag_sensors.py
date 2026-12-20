import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
import time

class DiagNode(Node):
    def __init__(self):
        super().__init__("diag_node")
        self.create_subscription(Twist, "/hiwonder1_/cmd_vel", self.cmd_cb, 10)
        self.create_subscription(Odometry, "/hiwonder1_/odom_raw", self.odom_cb, 10)
        self.create_subscription(Imu, "/hiwonder1_/imu", self.imu_cb, 10)
        
        self.last_cmd = 0.0
        self.last_odom_w = 0.0
        self.last_imu_w = 0.0
        
        self.timer = self.create_timer(0.5, self.timer_cb)
        self.f = open("/tmp/sensor_diag.log", "w")
        
    def cmd_cb(self, msg): self.last_cmd = msg.angular.z
    def odom_cb(self, msg): self.last_odom_w = msg.twist.twist.angular.z
    def imu_cb(self, msg): self.last_imu_w = msg.angular_velocity.z
    
    def timer_cb(self):
        if abs(self.last_cmd) > 0.01 or abs(self.last_imu_w) > 0.01:
            line = f"CMD_Z: {self.last_cmd: .3f} | ODOM_Z: {self.last_odom_w: .3f} | IMU_Z: {self.last_imu_w: .3f}\\n"
            self.f.write(line)
            self.f.flush()

rclpy.init()
node = DiagNode()
try:
    rclpy.spin(node)
except Exception:
    pass
EOF
chmod +x /home/ros2_hiwonder/diag_sensors.py
rm -f /tmp/sensor_diag.log
nohup python3 /home/ros2_hiwonder/diag_sensors.py > /dev/null 2>&1 &
