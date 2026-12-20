#!/usr/bin/env python3
"""docking_pid - drive limo2 straight in under the shelf using the pallet_finder target (one attempt).

Target: /<ns>/detected_dock_pose (odom frame, x-axis = drive-in direction), kept alive through the
blind stretch by pallet_finder. Robot pose: TF <fixed_frame> -> <base_frame>.

Errors in the TARGET frame:
  s   = along-track position (negative = before the target; done when s >= -stop_tolerance)
  e   = cross-track offset (+ = robot is left of the line)
  psi = robot heading minus target heading
Steering: PID on (psi_desired - psi) with psi_desired = -atan2(e, lookahead) (line following).
Speed: v_max, ramped down to v_min over the last slow_zone metres; never reverses.

Safety (any one -> zero velocity and exit):
  * finder not TRACKING/BLIND_HOLD, or no target for target_timeout
  * at the entry gate (robot front about to pass the legs) |e| > entry_max_lateral or |psi| > entry_max_yaw_deg
  * total time > timeout, start outside [start_min_dist, start_max_dist] before the target
  * Ctrl-C (publishes zeros on the way out)
dry_run:=true publishes on cmd_vel_dock_test instead of cmd_vel (wheels do not move).
Every cycle is logged to /tmp/dock_<time>.csv for tuning.
"""
import json
import math
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


class DockingPid(Node):
    def __init__(self):
        super().__init__('docking_pid')
        p = {
            'dry_run': True,
            'fixed_frame': 'limo2_odom', 'base_frame': 'limo2_base_footprint',
            'rate': 20.0,
            'v_max': 0.06, 'v_min': 0.03, 'w_max': 0.35, 'w_max_inside': 0.10,
            'kp': 1.5, 'ki': 0.0, 'kd': 0.1, 'i_limit': 0.2, 'lookahead': 0.20,
            'slow_zone': 0.15, 'stop_tolerance': 0.005,
            'front_overhang': 0.16,          # robot centre -> front bumper
            'drive_in_depth': 0.035,         # must match pallet_finder: target is this far past the legs
            'entry_margin': 0.03,            # gate is checked this far before the front reaches the legs
            'entry_max_lateral': 0.02, 'entry_max_yaw_deg': 4.0,
            'start_min_dist': 0.25, 'start_max_dist': 0.90, 'start_max_yaw_deg': 25.0,
            'target_timeout': 0.5, 'timeout': 60.0,
        }
        for k, v in p.items():
            self.declare_parameter(k, v)
        self.c = {k: self.get_parameter(k).value for k in p}
        self.add_on_set_parameters_callback(self._on_params)      # live tuning: ros2 param set

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self, spin_thread=True)
        self.target, self.target_t, self.finder_mode = None, None, 'UNKNOWN'
        self.create_subscription(PoseStamped, 'detected_dock_pose', self._on_target, 10)
        self.create_subscription(String, 'pallet_finder/status', self._on_status, 10)
        topic = 'cmd_vel_dock_test' if self.c['dry_run'] else 'cmd_vel'
        self.pub = self.create_publisher(Twist, topic, 10)

        self.state, self.t0 = 'WAIT', time.monotonic()
        self.i_err, self.prev_err, self.prev_t = 0.0, None, None
        self.gate_checked = False
        self.result = None
        self.csv = open('/tmp/dock_%s.csv' % time.strftime('%Y%m%d_%H%M%S'), 'w', buffering=1)  # line-buffered
        self.csv.write('t,state,s,e,psi_deg,err_deg,v,w,finder\n')
        self.timer = self.create_timer(1.0 / self.c['rate'], self._step)
        self.get_logger().info('docking_pid up: publishing on %s (%s)  log %s'
                               % (self.pub.topic_name, 'DRY RUN' if self.c['dry_run'] else 'LIVE', self.csv.name))

    def _on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == 'dry_run':
                return SetParametersResult(successful=False, reason='dry_run is fixed at start')
            if prm.name in self.c:
                self.c[prm.name] = prm.value
                self.get_logger().info('param %s = %s' % (prm.name, prm.value))
        return SetParametersResult(successful=True)

    def _on_target(self, msg):
        q = msg.pose.orientation
        self.target = (msg.pose.position.x, msg.pose.position.y, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z))
        self.target_t = time.monotonic()

    def _on_status(self, msg):
        try:
            self.finder_mode = json.loads(msg.data).get('mode', 'UNKNOWN')
        except ValueError:
            pass

    def _robot(self):
        tf = self.tf.lookup_transform(self.c['fixed_frame'], self.c['base_frame'], Time())
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return tf.transform.translation.x, tf.transform.translation.y, yaw

    def _send(self, v, w):
        t = Twist(); t.linear.x, t.angular.z = float(v), float(w); self.pub.publish(t)

    def _finish(self, state, why):
        for _ in range(3):
            self._send(0.0, 0.0)
        self.state, self.result = state, why
        self.get_logger().info('%s: %s' % (state, why))
        self.timer.cancel()

    def _step(self):
        now = time.monotonic()
        if now - self.t0 > self.c['timeout']:
            return self._finish('ABORT', 'timeout %.0f s' % self.c['timeout'])
        if self.target is None or now - self.target_t > self.c['target_timeout'] \
                or self.finder_mode not in ('TRACKING', 'BLIND_HOLD'):
            if self.state == 'WAIT' and now - self.t0 < 5.0:
                return                                   # give pallet_finder a moment at start
            return self._finish('ABORT', 'no valid target (finder %s)' % self.finder_mode)
        try:
            xr, yr, yawr = self._robot()
        except TransformException as e:
            return self._finish('ABORT', 'no TF: %s' % e)

        xt, yt, yawt = self.target
        dx, dy = xr - xt, yr - yt
        ct, st = math.cos(yawt), math.sin(yawt)
        s = ct * dx + st * dy
        e = -st * dx + ct * dy
        psi = _wrap(yawr - yawt)
        entry_s = -(self.c['drive_in_depth'] + self.c['front_overhang'])

        if self.state == 'WAIT':
            if not (self.c['start_min_dist'] <= -s <= self.c['start_max_dist']):
                return self._finish('ABORT', 'start %.3f m before target, allowed %.2f..%.2f'
                                    % (-s, self.c['start_min_dist'], self.c['start_max_dist']))
            if abs(math.degrees(psi)) > self.c['start_max_yaw_deg']:
                return self._finish('ABORT', 'start heading error %.1f deg' % math.degrees(psi))
            self.state = 'APPROACH'
            self.get_logger().info('start: s %.3f e %+.3f psi %+.1f deg' % (s, e, math.degrees(psi)))

        if s >= -self.c['stop_tolerance']:
            return self._finish('DONE', 'final s %+.3f m  e %+.3f m  psi %+.1f deg'
                                % (s, e, math.degrees(psi)))

        inside = s >= entry_s
        if not self.gate_checked and s >= entry_s - self.c['entry_margin']:
            self.gate_checked = True
            if abs(e) > self.c['entry_max_lateral'] or abs(math.degrees(psi)) > self.c['entry_max_yaw_deg']:
                return self._finish('ABORT', 'entry gate: e %+.3f m psi %+.1f deg (limits %.3f m, %.1f deg)'
                                    % (e, math.degrees(psi), self.c['entry_max_lateral'], self.c['entry_max_yaw_deg']))
            self.get_logger().info('entry gate passed: e %+.3f psi %+.1f deg' % (e, math.degrees(psi)))
            self.state = 'INSIDE'

        # steering: PID on heading towards a lookahead point on the target line
        err = _wrap(-math.atan2(e, self.c['lookahead']) - psi)
        dt = 1.0 / self.c['rate'] if self.prev_t is None else max(1e-3, now - self.prev_t)
        self.i_err = _clamp(self.i_err + err * dt, -self.c['i_limit'], self.c['i_limit'])
        d_err = 0.0 if self.prev_err is None else (err - self.prev_err) / dt
        self.prev_err, self.prev_t = err, now
        wlim = self.c['w_max_inside'] if inside else self.c['w_max']
        w = _clamp(self.c['kp'] * err + self.c['ki'] * self.i_err + self.c['kd'] * d_err, -wlim, wlim)

        v = self.c['v_max'] * min(1.0, -s / self.c['slow_zone'])
        if abs(err) > math.radians(10):
            v = self.c['v_min']
        v = _clamp(v, self.c['v_min'], self.c['v_max'])
        self._send(v, w)
        self.csv.write('%.2f,%s,%.4f,%.4f,%.2f,%.2f,%.3f,%.3f,%s\n' % (
            now - self.t0, self.state, s, e, math.degrees(psi), math.degrees(err), v, w, self.finder_mode))

    def close(self):
        self.csv.close()
        if self.result is None:
            for _ in range(3):
                self._send(0.0, 0.0)
            time.sleep(0.1)


def main():
    # No rclpy SIGINT handler: Ctrl-C must reach main() while the context is still valid, so the
    # zero-velocity stop below can still be published (2026-10-14: with the default handler the
    # context died first and the stop publish failed).
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DockingPid()
    try:
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.state, node.result = 'STOPPED', node.result or 'Ctrl-C'
        node.result = None if node.result == 'Ctrl-C' else node.result
    finally:
        node.close()
        print('RESULT:', node.state, node.result or 'Ctrl-C (zero velocity sent)', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
