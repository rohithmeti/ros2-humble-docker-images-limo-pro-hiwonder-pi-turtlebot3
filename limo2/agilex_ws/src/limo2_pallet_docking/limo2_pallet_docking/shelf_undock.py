#!/usr/bin/env python3
"""shelf_undock - reverse limo2 straight out from between the shelf legs on odom.

Used right after lowering the jack (drop / RMF ingestor /limo2/jack_down) so limo2 backs straight
clear of the 39 cm shelf legs (~0.65 m) BEFORE Nav2/RMF tries to rotate in place toward the next
waypoint (robot swing radius with the jack motor is ~0.26 m > 0.195 m half-gap).

Closed-loop on <fixed_frame> -> <base_frame>:
  * Freezes initial pose (x0, y0, yaw0) as the straight reverse axis.
  * Drives backward (v < 0) until backward distance >= distance (default 0.65 m).
  * Holds cross-track error e and heading error psi near zero with gentle steering
    (|w| <= w_max_inside while < inside_dist, then <= w_max).
  * Safety: if require_jack_down=True, checks jack_state_file == '0' before moving so it never
    drags an un-lowered shelf unexpectedly when called as part of drop.
"""
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener, TransformException


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


def _yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Abort(Exception):
    pass


class ShelfUndock(Node):
    def __init__(self):
        super().__init__('shelf_undock')
        p = {
            'dry_run': True,
            'fixed_frame': 'limo2_odom',
            'base_frame': 'limo2_base_footprint',
            'distance': 0.65,               # m straight reverse (clears 0.48 m legs + ~0.17 m margin)
            'inside_dist': 0.40,            # m while robot body/motor is still between the shelf legs
            'v_max': 0.06,                  # m/s reverse speed
            'v_min': 0.03,
            'slow_zone': 0.12,              # m ramp-down before stopping
            'stop_tolerance': 0.005,
            'kp': 1.5,
            'lookahead': 0.25,
            'w_max_inside': 0.08,           # rad/s tight limit while between the legs (3.5 cm side gap)
            'w_max': 0.15,
            'max_lateral_drift': 0.025,     # m abort if odom shows > 2.5 cm sideways drift inside legs
            'require_jack_down': True,
            'jack_state_file': '/home/agilex/esp32_jack/jack_state',
            'rate': 20.0,
            'timeout': 35.0,
        }
        for k, v in p.items():
            self.declare_parameter(k, v)
        self.c = {k: self.get_parameter(k).value for k in p}

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self, spin_thread=False)
        topic = 'cmd_vel_dock_test' if self.c['dry_run'] else 'cmd_vel'
        self.pub = self.create_publisher(Twist, topic, 10)
        self.t0 = time.monotonic()
        self.csv = open('/tmp/undock_%s.csv' % time.strftime('%Y%m%d_%H%M%S'), 'w', buffering=1)
        self.csv.write('t,back_m,e_m,psi_deg,v,w\n')
        self.get_logger().info('shelf_undock up: %s, distance %.2f m, log %s' % (
            'DRY RUN' if self.c['dry_run'] else 'LIVE', self.c['distance'], self.csv.name))

    def stop(self):
        for _ in range(4):
            if not self.c['dry_run']:
                self.pub.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.02)

    def robot_pose(self):
        deadline = time.monotonic() + 2.0
        last_err = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                tf = self.tf.lookup_transform(self.c['fixed_frame'], self.c['base_frame'], Time())
                return tf.transform.translation.x, tf.transform.translation.y, _yaw_q(tf.transform.rotation)
            except TransformException as e:
                last_err = e
        raise Abort('no TF %s -> %s: %s' % (self.c['fixed_frame'], self.c['base_frame'], last_err))

    def run(self):
        if self.c['require_jack_down'] and os.path.exists(self.c['jack_state_file']):
            st = open(self.c['jack_state_file']).read().strip()
            if st != '0':
                raise Abort("jack_state is '%s' (not '0' DOWN) - refusing to undock" % st)

        x0, y0, yaw0 = self.robot_pose()
        ux, uy = math.cos(yaw0), math.sin(yaw0)       # forward axis at start
        goal_d = self.c['distance']
        self.get_logger().info('start pose: (%.3f, %.3f, %+.1f deg) -> reversing %.3f m' % (
            x0, y0, math.degrees(yaw0), goal_d))

        if self.c['dry_run']:
            return 'DRY RUN: would reverse %.3f m along heading %+.1f deg' % (goal_d, math.degrees(yaw0))

        dt = 1.0 / self.c['rate']
        while True:
            if time.monotonic() - self.t0 > self.c['timeout']:
                raise Abort('timeout %.0f s' % self.c['timeout'])
            rclpy.spin_once(self, timeout_sec=dt)
            try:
                tf = self.tf.lookup_transform(self.c['fixed_frame'], self.c['base_frame'], Time())
            except TransformException as e:
                raise Abort('lost TF during undock: %s' % e)

            x, y = tf.transform.translation.x, tf.transform.translation.y
            yaw = _yaw_q(tf.transform.rotation)
            dx, dy = x - x0, y - y0
            # back_m = distance moved backward along -u; e = lateral offset (+ left of forward axis)
            back_m = -(ux * dx + uy * dy)
            e = -uy * dx + ux * dy
            psi = _wrap(yaw - yaw0)

            rem = goal_d - back_m
            if rem <= self.c['stop_tolerance']:
                self.stop()
                return 'final back %.3f m  e %+.3f m  psi %+.1f deg' % (back_m, e, math.degrees(psi))

            if back_m < self.c['inside_dist'] and abs(e) > self.c['max_lateral_drift']:
                raise Abort('lateral drift %.3f m > %.3f m inside legs - stopping' % (e, self.c['max_lateral_drift']))

            # While reversing (v < 0): positive w rotates CCW (+psi), which moves the rear to the RIGHT (-e)
            # and front to the LEFT (+e). To drive e -> 0 while moving backward, if e > 0 (robot drifted left
            # of line), we want yaw slightly > 0 (+psi) so moving backward (-u_robot) brings y back down!
            psi_des = math.atan2(e, self.c['lookahead'])
            err = _wrap(psi_des - psi)
            w_lim = self.c['w_max_inside'] if back_m < self.c['inside_dist'] else self.c['w_max']
            w = _clamp(self.c['kp'] * err, -w_lim, w_lim)

            speed = self.c['v_max'] * min(1.0, rem / self.c['slow_zone'])
            speed = _clamp(speed, self.c['v_min'], self.c['v_max'])
            v = -speed

            cmd = Twist()
            cmd.linear.x = float(v)
            cmd.angular.z = float(w)
            self.pub.publish(cmd)
            self.csv.write('%.2f,%.4f,%.4f,%.2f,%.3f,%.3f\n' % (
                time.monotonic() - self.t0, back_m, e, math.degrees(psi), v, w))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ShelfUndock()
    code = 1
    try:
        res = node.run()
        node.get_logger().info('DONE: %s' % res)
        print('RESULT: DONE', res, flush=True)
        code = 0
    except Abort as e:
        node.stop()
        node.get_logger().error('ABORT: %s' % e)
        print('RESULT: ABORT', e, flush=True)
    except KeyboardInterrupt:
        node.stop()
        print('RESULT: STOPPED Ctrl-C (zero velocity sent)', flush=True)
    finally:
        node.csv.close()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
