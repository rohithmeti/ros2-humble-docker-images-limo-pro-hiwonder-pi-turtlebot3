#!/usr/bin/env python3
"""nav_rates.py NS [seconds] - rate + age (now - header.stamp) of the localization/nav topics.
Run ON the robot so Wi-Fi is not in the numbers."""
import sys, time, statistics, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from tf2_msgs.msg import TFMessage
from map_msgs.msg import OccupancyGridUpdate

NS = sys.argv[1]; DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
TOPICS = [('scan', LaserScan, True), ('odom_raw', Odometry, True), ('imu', Imu, True), ('odom', Odometry, True),
          ('amcl_pose', PoseWithCovarianceStamped, True), ('local_costmap/costmap_updates', OccupancyGridUpdate, True),
          ('local_costmap/costmap', OccupancyGrid, True), ('plan', Path, True), ('cmd_vel_nav', Twist, False), ('cmd_vel', Twist, False)]

class M(Node):
    def __init__(self):
        super().__init__('nav_rates_probe')
        self.d = {}
        for t, typ, stamped in TOPICS:
            self.d[t] = ([], [])
            self.create_subscription(typ, f'/{NS}/{t}', lambda m, t=t, s=stamped: self.cb(t, m, s), qos_profile_sensor_data)
        self.d['tf map->odom'] = ([], [])
        self.d['tf odom->base'] = ([], [])
        self.create_subscription(TFMessage, '/tf', self.tf, 100)
        self.last_amcl_xy = None; self.jumps = []

    def age(self, st):
        now = self.get_clock().now().nanoseconds * 1e-9
        return now - (st.sec + st.nanosec * 1e-9)

    def cb(self, t, m, stamped):
        self.d[t][0].append(time.monotonic())
        if stamped: self.d[t][1].append(self.age(m.header.stamp))

    def tf(self, m):
        for tr in m.transforms:
            key = None
            if tr.header.frame_id == 'map' and tr.child_frame_id == f'{NS}_odom': key = 'tf map->odom'
            elif tr.header.frame_id == f'{NS}_odom' and tr.child_frame_id == f'{NS}_base_footprint': key = 'tf odom->base'
            if key:
                self.d[key][0].append(time.monotonic()); self.d[key][1].append(self.age(tr.header.stamp))
                if key == 'tf map->odom':
                    xy = (tr.transform.translation.x, tr.transform.translation.y)
                    if self.last_amcl_xy: self.jumps.append(((xy[0]-self.last_amcl_xy[0])**2 + (xy[1]-self.last_amcl_xy[1])**2) ** 0.5)
                    self.last_amcl_xy = xy

rclpy.init(); n = M(); end = time.monotonic() + DUR
while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.05)
print(f'{NS}: {DUR:.0f}s window   topic | Hz | age ms (median / max)')
for k, (ts, ages) in n.d.items():
    hz = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 2 else 0.0
    a = f'{statistics.median(ages)*1e3:7.1f} / {max(ages)*1e3:7.1f}' if ages else '      -'
    print(f'  {k:32s} {hz:6.1f}  {a}   (n={len(ts)})')
if n.jumps: print(f'  map->odom correction step: median {statistics.median(n.jumps)*100:.1f} cm, max {max(n.jumps)*100:.1f} cm')
