#!/usr/bin/env python3
"""pose_jumps.py NS seconds OUT.csv - record every AMCL map->odom correction and the robot's
map pose (map->odom * odom) while navigating; print a summary at the end.
A 'jump' = how far the robot's map pose moves at the instant AMCL changes map->odom."""
import sys, time, math, statistics, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from tf2_msgs.msg import TFMessage

NS, DUR, OUT = sys.argv[1], float(sys.argv[2]), sys.argv[3]
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def compose(a, b):  # (x,y,th) a*b
    return (a[0] + math.cos(a[2]) * b[0] - math.sin(a[2]) * b[1], a[1] + math.sin(a[2]) * b[0] + math.cos(a[2]) * b[1], a[2] + b[2])
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))

class P(Node):
    def __init__(self):
        super().__init__('pose_jump_probe')
        self.m2o = None; self.odom = None; self.jumps = []; self.moving_s = 0.0; self.dist = 0.0
        self.last_cmd = (0, 0, 0); self.last_t = time.monotonic(); self.cov = []
        self.f = open(OUT, 'w'); self.f.write('t,event,x,y,yaw_deg,jump_cm,jump_deg,cov_xy,cmd_vx,cmd_vy,cmd_wz\n')
        self.t0 = time.monotonic()
        self.create_subscription(TFMessage, '/tf', self.tf, 100)
        self.create_subscription(Odometry, f'/{NS}/odom', self.od, qos_profile_sensor_data)
        self.create_subscription(Twist, f'/{NS}/cmd_vel', self.cmd, 10)
        self.create_subscription(PoseWithCovarianceStamped, f'/{NS}/amcl_pose', self.amcl, 10)

    def pose(self): return compose(self.m2o, self.odom) if self.m2o and self.odom else None

    def row(self, ev, p, jc='', jd=''):
        c = self.cov[-1] if self.cov else ''
        self.f.write(f'{time.monotonic()-self.t0:.2f},{ev},{p[0]:.3f},{p[1]:.3f},{math.degrees(p[2]):.1f},{jc},{jd},{c},'
                     f'{self.last_cmd[0]:.3f},{self.last_cmd[1]:.3f},{self.last_cmd[2]:.3f}\n')

    def tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == f'{NS}_odom':
                new = (t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation))
                if self.m2o and self.odom and (abs(new[0]-self.m2o[0]) + abs(new[1]-self.m2o[1]) + abs(wrap(new[2]-self.m2o[2]))) > 1e-6:
                    before = self.pose(); self.m2o = new; after = self.pose()
                    jc = math.hypot(after[0]-before[0], after[1]-before[1]) * 100; jd = math.degrees(abs(wrap(after[2]-before[2])))
                    self.jumps.append((jc, jd)); self.row('amcl_correction', after, f'{jc:.1f}', f'{jd:.2f}')
                else:
                    self.m2o = new

    def od(self, m):
        new = (m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))
        if self.odom: self.dist += math.hypot(new[0]-self.odom[0], new[1]-self.odom[1])
        self.odom = new
        now = time.monotonic()
        if any(abs(v) > 1e-3 for v in self.last_cmd): self.moving_s += now - self.last_t
        self.last_t = now
        p = self.pose()
        if p and int(now * 5) != int((now - 0.034) * 5): self.row('pose', p)   # ~5 Hz track

    def cmd(self, m): self.last_cmd = (m.linear.x, m.linear.y, m.angular.z)
    def amcl(self, m): self.cov.append(f'{math.sqrt(max(m.pose.covariance[0], m.pose.covariance[7]))*100:.1f}')

rclpy.init(); n = P(); end = time.monotonic() + DUR
while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.05)
n.f.close()
J = n.jumps
print(f'{NS}: {DUR:.0f}s, driven {n.dist:.2f} m, moving {n.moving_s:.0f}s, AMCL corrections {len(J)}')
if J:
    jc = sorted(j[0] for j in J); jd = sorted(j[1] for j in J)
    q = lambda v, p: v[min(len(v)-1, int(p*len(v)))]
    print(f'  jump size  cm : median {statistics.median(jc):.1f}  p90 {q(jc,.9):.1f}  max {max(jc):.1f}')
    print(f'  jump size deg : median {statistics.median(jd):.2f}  p90 {q(jd,.9):.2f}  max {max(jd):.2f}')
    print(f'  jumps > 5 cm: {sum(1 for v in jc if v > 5)}   > 3 deg: {sum(1 for v in jd if v > 3)}')
if n.cov: print(f'  AMCL std-dev (cm) last: {n.cov[-1]}  max: {max(float(c) for c in n.cov)}')
print(f'  csv: {OUT}')
