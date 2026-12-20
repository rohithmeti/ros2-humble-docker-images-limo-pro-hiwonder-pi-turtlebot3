#!/usr/bin/env python3
"""shelf_stage - bring limo2 from an arbitrary (tilted / offset) start in front of the shelf to a
STAGING pose on the shelf axis, square to it, then hand over to docking_pid.

Why (2026-10-14): docking_pid only handles starts within about +-10 deg / +-5 cm. Nav2's MPPI cannot
do this part either (robot_radius 0.20 -> 0.40 m circle > 0.39 m leg gap, goal tolerance 0.15 m /
0.25 rad, legs are costmap obstacles). Pattern as in opennav_docking (staging pose -> detection ->
final approach), but the staging move is TURN-DRIVE-TURN rather than the graceful spiral: it ends
square-on, which gives the fine (PnP) tag estimate its best view for the final approach.

Sequence (all motion in the odom frame, robot stops before every measurement):
  ACQUIRE  wait for the coarse (pixel-based) shelf estimate; if only one tag decodes, rotate in
           small steps towards the missing one, stop, wait settle_time, look again.
  MEASURE  stand still settle_time, take the coarse target T (x, y, yaw) and freeze it in odom.
  STAGE    S = T - staging_dist along the shelf axis, heading = T.yaw.
           turn to face S (or to face away from it and reverse if S is behind), drive straight,
           turn to S.yaw. In-place rotation only when the robot centre is >= min_leg_clearance
           from both legs (swing radius with the jack motor ~0.26 m).
  RELOCK   call pallet_finder/reset, stand still, wait for the FINE estimate to be TRACKING with
           both tags; check the robot is inside docking_pid's start envelope.
  DONE     exit 0 -> the wrapper starts docking_pid.
Anything else -> zero velocity, exit 1. dry_run:=true: compute and print the plan, publish nothing.
"""
import json
import math
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


def _yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Abort(Exception):
    pass


class ShelfStage(Node):
    def __init__(self):
        super().__init__('shelf_stage')
        p = {
            'dry_run': True,
            'fixed_frame': 'limo2_odom', 'base_frame': 'limo2_base_footprint',
            'staging_dist': 0.68,        # robot centre this far before the target (runs 2-7 started at 0.65-0.71)
            'min_stage_move': 0.10, 'skip_lateral': 0.06, 'skip_yaw_deg': 6.0, 'skip_dist_tol': 0.12,   # already good enough -> no staging
            'w_max': 0.30, 'w_min': 0.12, 'k_w': 1.5, 'yaw_tol_deg': 1.5,
            'v_max': 0.08, 'v_min': 0.03, 'k_v': 0.8, 'pos_tol': 0.01, 'v_rev_max': 0.08,
            'settle_time': 1.2, 'search_step_deg': 12.0, 'search_max_steps': 4,
            'min_leg_clearance': 0.35,
            'tag_left_id': 22, 'tag_right_id': 23, 'tag_spacing': 0.40, 'drive_in_depth': 0.060, 'lateral_offset': 0.015,   # same as pallet_finder
            'relock_timeout': 10.0, 'relock_stable_time': 1.0,
            'relock_max_dpos': 0.01, 'relock_max_dyaw_deg': 0.7,
            'dock_start_min': 0.25, 'dock_start_max': 0.90, 'dock_start_yaw_deg': 3.0, 'dock_start_lateral': 0.05,
            'refine_yaw_deg': 2.0, 'refine_max': 2,
            'timeout': 90.0, 'rate': 20.0,
        }
        for k, v in p.items():
            self.declare_parameter(k, v)
        self.c = {k: self.get_parameter(k).value for k in p}
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self, spin_thread=True)
        self.coarse = None; self.coarse_t = None
        self.status = {}
        self.create_subscription(PoseStamped, 'detected_dock_pose_coarse', self._on_coarse, 10)
        self.create_subscription(String, 'pallet_finder/status', self._on_status, 10)
        self.pub = self.create_publisher(Twist, 'cmd_vel_dock_test' if self.c['dry_run'] else 'cmd_vel', 10)
        self.reset_cli = self.create_client(Trigger, 'pallet_finder/reset')
        self.t0 = time.monotonic()
        self.csv = open('/tmp/stage_%s.csv' % time.strftime('%Y%m%d_%H%M%S'), 'w', buffering=1)
        self.csv.write('t,phase,x,y,yaw_deg,v,w,note\n')
        self.phase = 'ACQUIRE'
        self.get_logger().info('shelf_stage up (%s), log %s' % ('DRY RUN' if self.c['dry_run'] else 'LIVE', self.csv.name))

    # ------------------------------------------------------------------ io
    def _on_coarse(self, msg):
        self.coarse = (msg.pose.position.x, msg.pose.position.y, _yaw_q(msg.pose.orientation)); self.coarse_t = time.monotonic()

    def _on_status(self, msg):
        try:
            self.status = json.loads(msg.data)
        except ValueError:
            pass

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            self._check_timeout()

    def _check_timeout(self):
        if time.monotonic() - self.t0 > self.c['timeout']:
            raise Abort('timeout %.0f s' % self.c['timeout'])

    def robot(self):
        try:
            tf = self.tf.lookup_transform(self.c['fixed_frame'], self.c['base_frame'], Time())
        except TransformException as e:
            raise Abort('no TF: %s' % e)
        return tf.transform.translation.x, tf.transform.translation.y, _yaw_q(tf.transform.rotation)

    def send(self, v, w, note=''):
        if not self.c['dry_run']:
            t = Twist(); t.linear.x, t.angular.z = float(v), float(w); self.pub.publish(t)
        x, y, yaw = self.robot()
        self.csv.write('%.2f,%s,%.4f,%.4f,%.2f,%.3f,%.3f,%s\n' % (time.monotonic() - self.t0, self.phase, x, y, math.degrees(yaw), v, w, note))

    def stop(self):
        for _ in range(3):
            if not self.c['dry_run']:
                self.pub.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.02)

    # ------------------------------------------------------------------ geometry
    def legs(self, T):
        """Leg (tag) positions implied by target T, as pallet_finder builds T from them."""
        xt, yt, yawt = T
        n = (math.cos(yawt), math.sin(yawt)); u = (-n[1], n[0])       # u = right->left along the legs
        mx = xt - self.c['drive_in_depth'] * n[0] - self.c['lateral_offset'] * u[0]
        my = yt - self.c['drive_in_depth'] * n[1] - self.c['lateral_offset'] * u[1]
        h = self.c['tag_spacing'] / 2.0
        return (mx + h * u[0], my + h * u[1]), (mx - h * u[0], my - h * u[1])

    def in_target_frame(self, T, x, y, yaw):
        xt, yt, yawt = T; dx, dy = x - xt, y - yt; c, s = math.cos(yawt), math.sin(yawt)
        return c * dx + s * dy, -s * dx + c * dy, _wrap(yaw - yawt)        # s, e, psi

    def leg_clearance(self, T):
        x, y, _ = self.robot()
        return min(math.hypot(x - lx, y - ly) for lx, ly in self.legs(T))

    # ------------------------------------------------------------------ motions (closed loop on odom)
    def rotate_to(self, yaw_goal, T=None, why=''):
        if T is not None and self.leg_clearance(T) < self.c['min_leg_clearance']:
            raise Abort('rotation refused: robot centre %.2f m from a leg (< %.2f)' % (self.leg_clearance(T), self.c['min_leg_clearance']))
        tol = math.radians(self.c['yaw_tol_deg'])
        while True:
            self._check_timeout()
            _, _, yaw = self.robot()
            err = _wrap(yaw_goal - yaw)
            if abs(err) < tol:
                break
            w = _clamp(self.c['k_w'] * err, -self.c['w_max'], self.c['w_max'])
            if abs(w) < self.c['w_min']:
                w = math.copysign(self.c['w_min'], err)
            self.send(0.0, w, 'rotate %s' % why)
            rclpy.spin_once(self, timeout_sec=1.0 / self.c['rate'])
        self.stop()

    def drive_to(self, gx, gy, backward):
        while True:
            self._check_timeout()
            x, y, yaw = self.robot()
            hd = yaw + (math.pi if backward else 0.0)
            dx, dy = gx - x, gy - y
            along = math.cos(hd) * dx + math.sin(hd) * dy        # remaining distance along the drive direction
            if along <= self.c['pos_tol']:
                break
            dist = math.hypot(dx, dy)
            vmax = self.c['v_rev_max'] if backward else self.c['v_max']
            v = _clamp(self.c['k_v'] * along, self.c['v_min'], vmax)
            w = 0.0
            if dist > 0.08:                                       # keep pointing at the goal while far
                w = _clamp(self.c['k_w'] * _wrap(math.atan2(dy, dx) - hd), -0.15, 0.15)
            self.send(-v if backward else v, w, 'drive')
            rclpy.spin_once(self, timeout_sec=1.0 / self.c['rate'])
        self.stop()

    # ------------------------------------------------------------------ phases
    def acquire(self):
        self.phase = 'ACQUIRE'
        self.spin_for(self.c['settle_time'])
        _, _, yaw0 = self.robot()
        blind_sweep_deg = [-15.0, -30.0, -45.0, -60.0, +15.0, +30.0, +45.0, +60.0]
        blind_idx = 0
        max_steps = max(self.c['search_max_steps'], len(blind_sweep_deg) + 4)
        for step in range(max_steps + 1):
            if self.coarse_t is not None and time.monotonic() - self.coarse_t < 0.5:
                return
            if step == max_steps or self.c['dry_run']:
                break
            # which way? turn towards the leg whose tag is missing: only the RIGHT tag visible -> the left
            # leg is further left -> rotate left (+); only the LEFT tag visible -> rotate right (-).
            # 2026-11-25: if visible is [] (e.g. narrow trimmed white border blending into dark background),
            # do a gentle +-24 deg sweep around yaw0 before giving up.
            vis = self.status.get('visible', [])
            if self.c['tag_left_id'] in vis and self.c['tag_right_id'] in vis:
                self.get_logger().info('both tags %s in view: holding still up to 4 s for coarse lock' % vis)
                w_end = time.monotonic() + 4.0
                while time.monotonic() < w_end:
                    rclpy.spin_once(self, timeout_sec=0.05)
                    if self.coarse_t is not None and time.monotonic() - self.coarse_t < 0.5:
                        return
                if blind_idx < len(blind_sweep_deg):
                    off = blind_sweep_deg[blind_idx]; blind_idx += 1
                    goal_yaw = yaw0 + math.radians(off)
                else:
                    break
            elif self.c['tag_right_id'] in vis and self.c['tag_left_id'] not in vis:
                _, _, yaw = self.robot()
                goal_yaw = yaw + math.radians(self.c['search_step_deg'])
                self.get_logger().info('only R tag visible: search step %d, rotating %+.0f deg' % (step + 1, self.c['search_step_deg']))
            elif self.c['tag_left_id'] in vis and self.c['tag_right_id'] not in vis:
                _, _, yaw = self.robot()
                goal_yaw = yaw - math.radians(self.c['search_step_deg'])
                self.get_logger().info('only L tag visible: search step %d, rotating %+.0f deg' % (step + 1, -self.c['search_step_deg']))
            elif not vis and blind_idx < len(blind_sweep_deg):
                off = blind_sweep_deg[blind_idx]
                blind_idx += 1
                goal_yaw = yaw0 + math.radians(off)
                self.get_logger().info('no tag decoded yet: blind sweep %d to %+.0f deg from start' % (blind_idx, off))
            else:
                raise Abort('no shelf tag visible (visible ids %s) - place the robot facing the shelf' % vis)
            self.rotate_to(goal_yaw, why='search')
            self.spin_for(self.c['settle_time'])
        raise Abort('shelf not acquired: coarse estimate needs both tags (finder status %s)' % json.dumps(self.status.get('coarse')))

    def measure(self):
        self.phase = 'MEASURE'
        samples, end = [], time.monotonic() + self.c['settle_time']
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.coarse is not None and time.monotonic() - self.coarse_t < 0.5:
                samples.append(self.coarse)
        if len(samples) < 5:
            raise Abort('coarse estimate lost while measuring (%d samples)' % len(samples))
        xs = sorted(s[0] for s in samples); ys = sorted(s[1] for s in samples)
        yaw = math.atan2(sum(math.sin(s[2]) for s in samples), sum(math.cos(s[2]) for s in samples))
        T = (xs[len(xs) // 2], ys[len(ys) // 2], yaw)
        return T

    def run(self):
        self.acquire()
        T = self.measure()
        x, y, yaw = self.robot()
        s, e, psi = self.in_target_frame(T, x, y, yaw)
        self.get_logger().info('coarse target: robot is s %.3f e %+.3f psi %+.1f deg from it; coarse spacing %s; leg clearance %.2f m'
                               % (s, e, math.degrees(psi), self.status.get('coarse', {}).get('spacing'), self.leg_clearance(T)))
        st = self.c['staging_dist']
        if abs(e) <= self.c['skip_lateral'] and abs(math.degrees(psi)) <= self.c['skip_yaw_deg'] and abs(-s - st) <= self.c['skip_dist_tol']:
            self.get_logger().info('already inside the staging envelope - no staging move')
        else:
            self.phase = 'STAGE'
            xt, yt, yawt = T
            gx, gy = xt - st * math.cos(yawt), yt - st * math.sin(yawt)
            dx, dy = gx - x, gy - y
            dist = math.hypot(dx, dy)
            bearing = _wrap(math.atan2(dy, dx) - yaw)
            backward = abs(bearing) > math.pi / 2
            face = math.atan2(dy, dx) + (math.pi if backward else 0.0)
            self.get_logger().info('plan: turn %+.0f deg, %s %.3f m, turn to shelf axis (%+.1f deg from now)'
                                   % (math.degrees(_wrap(face - yaw)), 'REVERSE' if backward else 'forward', dist,
                                      math.degrees(_wrap(yawt - yaw))))
            if self.c['dry_run']:
                return 'DRY RUN: plan only'
            # a short move is not worth a big turn-drive-turn (2026-10-14: a 6 cm reverse cost a -59 deg turn
            # and back); docking_pid corrects a few cm of lateral offset by itself
            if dist >= self.c['min_stage_move']:
                self.rotate_to(face, T, 'face staging')
                self.drive_to(gx, gy, backward)
            self.rotate_to(yawt, T, 'to shelf axis')
        if self.c['dry_run']:
            return 'DRY RUN: plan only (no staging needed)'
        # RELOCK: fresh fine estimate from the square-on view; then REFINE the heading from the FINE
        # estimate (2026-11-16: the coarse axis from 1.4 m left the robot 4.4 deg off at 0.56 m and
        # docking_pid hit the entry gate at 5.5 deg).
        # Heading refine uses the COARSE (pixel) estimate: 2026-11-16 rotation check: coarse target yaw
        # spread 3.4 deg while the robot turned +-15 deg, fine (PnP) 46 deg; refining with the fine yaw
        # (+9.3 deg) turned the robot the wrong way and lost tag 23.
        for attempt in range(self.c['refine_max'] + 1):
            self.spin_for(self.c['settle_time'])
            cyaw = (self.status.get('coarse') or {}).get('yaw_deg')
            if cyaw is None or abs(cyaw) <= self.c['refine_yaw_deg'] or attempt == self.c['refine_max']:
                break
            self.phase = 'REFINE'
            _, _, yaw = self.robot()
            self.get_logger().info('refine %d: coarse yaw error %+.1f deg -> rotating in place' % (attempt + 1, cyaw))
            self.rotate_to(yaw + math.radians(cyaw), T, 'refine heading')
        self._relock()
        self.get_logger().info('hand-over headings: fine %s deg, coarse %s deg' % (
            self.status.get('yaw_deg'), (self.status.get('coarse') or {}).get('yaw_deg')))
        ahead, left, ydeg = self.status.get('ahead'), self.status.get('left'), self.status.get('yaw_deg')
        if ahead is None or not (self.c['dock_start_min'] <= ahead <= self.c['dock_start_max']) \
                or abs(left) > self.c['dock_start_lateral'] or abs(ydeg) > self.c['dock_start_yaw_deg']:
            raise Abort('after staging the fine target is ahead %s left %s yaw %s - outside the docking envelope' % (ahead, left, ydeg))
        return 'staged: fine target ahead %.3f left %+.3f yaw %+.1f deg' % (ahead, left, ydeg)

    def _relock(self):
        self.phase = 'RELOCK'
        if not self.reset_cli.wait_for_service(timeout_sec=2.0):
            raise Abort('pallet_finder/reset service not available')
        fut = self.reset_cli.call_async(Trigger.Request())
        while not fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        self.spin_for(self.c['settle_time'])
        # Wait until the fine estimate is TRACKING and STABLE (not a frame count): after the reset its
        # filter needs a few seconds, and in bright light one tag may only decode intermittently
        # (2026-10-14: 10 two-tag frames were demanded and never came although the estimate was fine;
        # on the run before, the handover came before the filter settled and docking_pid saw a 7.8 cm jump).
        hist, end = [], time.monotonic() + self.c['relock_timeout']
        stable = False
        while time.monotonic() < end and not stable:
            self.spin_for(0.05)
            st_ = self.status
            if st_.get('mode') != 'TRACKING' or st_.get('ahead') is None:
                hist = []
                continue
            now = time.monotonic()
            hist.append((now, st_['ahead'], st_['left'], st_['yaw_deg']))
            hist = [h for h in hist if now - h[0] <= self.c['relock_stable_time']]
            if now - hist[0][0] >= self.c['relock_stable_time'] * 0.9:
                da = max(h[1] for h in hist) - min(h[1] for h in hist)
                dl = max(h[2] for h in hist) - min(h[2] for h in hist)
                dy = max(h[3] for h in hist) - min(h[3] for h in hist)
                stable = da <= self.c['relock_max_dpos'] and dl <= self.c['relock_max_dpos'] and dy <= self.c['relock_max_dyaw_deg']
        if not stable:
            raise Abort('fine re-lock not stable within %.0f s (finder %s)' % (self.c['relock_timeout'], json.dumps(self.status)))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ShelfStage()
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
