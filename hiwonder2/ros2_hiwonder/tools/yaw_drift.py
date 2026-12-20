#!/usr/bin/env python3
"""yaw_drift.py NS [seconds] - robot standing still: where does the heading drift come from?
Reports gyro z mean (bias), wheel yaw-rate mean, EKF odom yaw change, AMCL map->odom yaw change."""
import sys, time, math, statistics, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

NS = sys.argv[1]; DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

class N(Node):
    def __init__(self):
        super().__init__('yaw_drift_probe')
        self.gz, self.wz, self.oyaw, self.myaw = [], [], [], []
        self.create_subscription(Imu, f'/{NS}/imu', lambda m: self.gz.append(m.angular_velocity.z), qos_profile_sensor_data)
        self.create_subscription(Odometry, f'/{NS}/odom_raw', lambda m: self.wz.append(m.twist.twist.angular.z), qos_profile_sensor_data)
        self.create_subscription(Odometry, f'/{NS}/odom', lambda m: self.oyaw.append((time.monotonic(), yaw(m.pose.pose.orientation))), qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf', self.tf, 100)

    def tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == f'{NS}_odom':
                self.myaw.append((time.monotonic(), yaw(t.transform.rotation)))

def span(series):
    if len(series) < 2: return float('nan'), float('nan')
    d = math.degrees(math.atan2(math.sin(series[-1][1] - series[0][1]), math.cos(series[-1][1] - series[0][1])))
    return d, d / (series[-1][0] - series[0][0]) * 60.0

rclpy.init(); n = N(); end = time.monotonic() + DUR
while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.05)
gz = statistics.mean(n.gz) if n.gz else float('nan'); wz = statistics.mean(n.wz) if n.wz else float('nan')
od, odm = span(n.oyaw); md, mdm = span(n.myaw)
print(f'{NS} standing still {DUR:.0f}s:')
print(f'  IMU gyro z mean      {gz:+.5f} rad/s  = {math.degrees(gz)*60:+.2f} deg/min  (n={len(n.gz)}, std {statistics.pstdev(n.gz) if n.gz else 0:.4f})')
print(f'  wheel yaw-rate mean  {wz:+.5f} rad/s  = {math.degrees(wz)*60:+.2f} deg/min  (n={len(n.wz)})')
print(f'  EKF odom yaw change  {od:+.2f} deg  ({odm:+.2f} deg/min)')
print(f'  AMCL map->odom yaw   {md:+.2f} deg  ({mdm:+.2f} deg/min)   total heading drift in map = {od+md:+.2f} deg')
