#!/usr/bin/env python3
"""heading_hold.py - hiwonder2 (mecanum, heading-locked) yaw hold. 2026-12-14, TEMP Map 2 staging.

The heading-lock stack never rotates (MPPI wz_max 0, smoother clamps wz 0) and the chassis has no wheel encoders,
so slip / gyro bias turned the robot ~10 deg/min with nothing to correct it (measured 2026-12-14: -46 -> -162 deg in
11 min). This node sits between the velocity smoother and the driver:
    /<ns>/cmd_vel_hold_in (smoother output, wz = 0)  ->  + wz correction from map->base yaw  ->  /<ns>/cmd_vel
Correction only while driving (|v| > 0.02 m/s); parked robots are never rotated (docks are 0.6 m apart).
"""
import math, time, argparse
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import tf2_ros

def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

class HeadingHold(Node):
    def __init__(self, ns, lock_deg, kp, wz_max, deadband_deg):
        super().__init__('heading_hold', namespace=ns)
        self.ns, self.lock = ns, math.radians(lock_deg)
        self.kp, self.wz_max, self.deadband = kp, wz_max, math.radians(deadband_deg)
        self.buf = tf2_ros.Buffer(); self.tl = tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(Twist, f'/{ns}/cmd_vel', 10)
        self.create_subscription(Twist, f'/{ns}/cmd_vel_hold_in', self.cb, 10)
        self.base = None
        self.last_log = 0.0
        self.get_logger().info(f'heading hold: lock {lock_deg:.1f} deg, kp {kp}, |wz| <= {wz_max} rad/s, deadband {deadband_deg} deg')

    def yaw(self):
        for fr in ([self.base] if self.base else [f'{self.ns}_base_footprint', f'{self.ns}_base_link']):
            try:
                t = self.buf.lookup_transform('map', fr, rclpy.time.Time())
                self.base = fr
                return yaw_of(t.transform.rotation)
            except Exception:
                continue
        return None

    def cb(self, m):
        out = Twist(); out.linear = m.linear; out.angular.z = 0.0
        moving = math.hypot(m.linear.x, m.linear.y) > 0.02
        y = self.yaw() if moving else None
        if y is not None:
            err = math.atan2(math.sin(self.lock - y), math.cos(self.lock - y))
            if abs(err) > self.deadband:
                out.angular.z = max(-self.wz_max, min(self.wz_max, self.kp * err))
            now = time.monotonic()
            if now - self.last_log > 10.0:
                self.last_log = now
                self.get_logger().info(f'yaw {math.degrees(y):.1f} deg, error {math.degrees(err):+.1f} deg, wz {out.angular.z:+.2f}')
        self.pub.publish(out)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ns', default='hiwonder2')
    ap.add_argument('--lock-deg', type=float, default=-19.5)   # hiwonder2 locked heading on Map 2 (dock pose, ~hall axis -19 deg)
    ap.add_argument('--kp', type=float, default=1.0)
    ap.add_argument('--wz-max', type=float, default=0.3)
    ap.add_argument('--deadband-deg', type=float, default=1.0)
    a, _ = ap.parse_known_args()
    rclpy.init(); n = HeadingHold(a.ns, a.lock_deg, a.kp, a.wz_max, a.deadband_deg)
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass

if __name__ == '__main__':
    main()
