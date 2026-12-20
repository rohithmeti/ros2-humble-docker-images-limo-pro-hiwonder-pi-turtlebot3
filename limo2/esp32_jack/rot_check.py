#!/usr/bin/env python3
"""rot_check.py - rotate limo2 in place (+15, -15, 0 deg) in front of the shelf and check whether the
shelf target (fine + coarse, published in limo2_odom) stays put. A drifting target while the robot only
rotates means odometry heading error or target-estimate drift. 2026-11-16."""
import json, math, statistics as st, time, rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

def yaw_q(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi

class R(Node):
    def __init__(self):
        super().__init__('rot_check')
        self.tf = Buffer(); TransformListener(self.tf, self, spin_thread=True)
        self.fine = self.coarse = None; self.status = {}
        self.create_subscription(PoseStamped, '/limo2/detected_dock_pose', lambda m: setattr(self, 'fine', m), 10)
        self.create_subscription(PoseStamped, '/limo2/detected_dock_pose_coarse', lambda m: setattr(self, 'coarse', m), 10)
        self.create_subscription(String, '/limo2/pallet_finder/status', self._st, 10)
        self.pub = self.create_publisher(Twist, '/limo2/cmd_vel', 10)
    def _st(self, m):
        try: self.status = json.loads(m.data)
        except ValueError: pass
    def yaw(self):
        t = self.tf.lookup_transform('limo2_odom', 'limo2_base_footprint', Time()); return yaw_q(t.transform.rotation)
    def spin(self, s):
        e = time.monotonic() + s
        while time.monotonic() < e: rclpy.spin_once(self, timeout_sec=0.02)
    def cmd(self, w):
        t = Twist(); t.angular.z = float(w); self.pub.publish(t)
    def rotate_to(self, goal):
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8:
            err = wrap(goal - self.yaw())
            if abs(err) < math.radians(1.0): break
            w = max(-0.3, min(0.3, 1.5 * err)); w = math.copysign(max(abs(w), 0.12), err)
            self.cmd(w); self.spin(0.05)
        for _ in range(3): self.cmd(0.0); self.spin(0.03)
    def sample(self, label, secs=2.5):
        self.spin(1.2)                       # settle: camera lag + filter
        f, c, e = [], [], time.monotonic() + secs
        while time.monotonic() < e:
            self.spin(0.05)
            if self.fine is not None: f.append((self.fine.pose.position.x, self.fine.pose.position.y, yaw_q(self.fine.pose.orientation)))
            if self.coarse is not None: c.append((self.coarse.pose.position.x, self.coarse.pose.position.y, yaw_q(self.coarse.pose.orientation)))
        def med(v): return None if not v else (st.median(x[0] for x in v), st.median(x[1] for x in v), st.median(x[2] for x in v))
        r = {'label': label, 'robot_yaw': math.degrees(self.yaw()), 'fine': med(f), 'coarse': med(c), 'mode': self.status.get('mode'), 'vis': self.status.get('visible')}
        print('%-6s robot yaw %+7.1f | fine %s | coarse %s | %s %s' % (label, r['robot_yaw'],
              '(%.3f, %.3f, %+.1f)' % (r['fine'][0], r['fine'][1], math.degrees(r['fine'][2])) if r['fine'] else '-',
              '(%.3f, %.3f, %+.1f)' % (r['coarse'][0], r['coarse'][1], math.degrees(r['coarse'][2])) if r['coarse'] else '-',
              r['mode'], r['vis']), flush=True)
        return r

rclpy.init(); n = R(); n.spin(2.0)
y0 = n.yaw(); res = [n.sample('start')]
for d, lab in ((15, '+15'), (-15, '-15'), (0, 'back')):
    n.rotate_to(y0 + math.radians(d)); res.append(n.sample(lab))
for k in ('fine', 'coarse'):
    v = [r[k] for r in res if r[k]]
    if len(v) >= 2:
        dx = max(x[0] for x in v) - min(x[0] for x in v); dy = max(x[1] for x in v) - min(x[1] for x in v)
        dyaw = max(math.degrees(x[2]) for x in v) - min(math.degrees(x[2]) for x in v)
        print('%-6s target spread over the rotations: x %.3f m, y %.3f m, yaw %.1f deg' % (k, dx, dy, dyaw))
        if k == 'fine': print('VERDICT', 'STABLE' if max(dx, dy) <= 0.02 and dyaw <= 2.5 else 'DRIFT')
