#!/usr/bin/env python3
"""pallet_finder - shelf leg AprilTags -> docking target pose for limo2.

Input : /<ns>/tag_detections (isaac_ros_apriltag_interfaces/AprilTagDetectionArray), poses in the
        camera optical frame; TF <fixed_frame> <- camera and <fixed_frame> <- <base_frame>.
Output: /<ns>/detected_dock_pose (geometry_msgs/PoseStamped, frame <fixed_frame>):
          position = midpoint of the two leg tags, pushed drive_in_depth into the shelf
                     (+ lateral_offset along the leg line),
          x-axis   = drive-in direction (perpendicular to the leg line, into the shelf).
        /<ns>/pallet_finder/status (std_msgs/String, JSON): mode, spacing, target in the robot frame.

Why it holds the pose ("BLIND_HOLD"): the camera loses both tags once it is ~0.31 m from the leg
line, but the robot must drive ~0.43 m further. The estimate is kept fixed in the odom frame and
re-published with a fresh stamp until the robot has travelled blind_max_travel or blind_max_time
has passed. Only the leg-line geometry from BOTH tag positions sets the yaw - single-tag
orientation from the detector is unreliable at this tag size (seen up to 13 deg off when square-on).

COARSE estimate (2026-10-14, for shelf_stage only): at oblique views (~40 deg) the detector's PnP
position of the far tag is wrong (spacing read 0.334 m instead of 0.40), but the pixel geometry is
not: bearing from the tag's centre pixel and depth = fy' * tag_size / (vertical edge length in px)
were exact at 0.4 / 0.6 / 1.0 m. That estimate is published on detected_dock_pose_coarse with a
looser spacing gate and no blind hold. The fine (PnP) estimate stays the one docking_pid uses,
because lateral_offset / drive_in_depth were tuned against it.
Service pallet_finder/reset (std_srvs/Trigger) clears both estimates (shelf_stage calls it once the
robot is square to the shelf, so the fine estimate restarts from a straight-on view).
"""
import collections
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from sensor_msgs.msg import CameraInfo
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from isaac_ros_apriltag_interfaces.msg import AprilTagDetectionArray


def _transform_point(tf, p):
    """Apply a geometry_msgs/TransformStamped to an (x, y, z) point."""
    t, q = tf.transform.translation, tf.transform.rotation
    x, y, z = p
    # v' = q v q*  (expanded rotation)
    ix = q.w * x + q.y * z - q.z * y
    iy = q.w * y + q.z * x - q.x * z
    iz = q.w * z + q.x * y - q.y * x
    iw = -q.x * x - q.y * y - q.z * z
    rx = ix * q.w + iw * -q.x + iy * -q.z - iz * -q.y
    ry = iy * q.w + iw * -q.y + iz * -q.x - ix * -q.z
    rz = iz * q.w + iw * -q.z + ix * -q.y - iy * -q.x
    return (rx + t.x, ry + t.y, rz + t.z)


def _yaw_of(tf):
    q = tf.transform.rotation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class PalletFinder(Node):
    def __init__(self):
        super().__init__('pallet_finder')
        p = {
            'tag_left_id': 22, 'tag_right_id': 23, 'tag_spacing': 0.40, 'spacing_tolerance': 0.03,
            'drive_in_depth': 0.035, 'lateral_offset': 0.0,
            'fixed_frame': 'limo2_odom', 'base_frame': 'limo2_base_footprint',
            'publish_rate': 20.0, 'max_tag_age': 0.3, 'blind_max_travel': 0.55, 'blind_max_time': 30.0,
            'min_consistent': 5, 'filter_alpha': 0.3, 'reset_jump': 0.15,
            'tag_size': 0.039, 'coarse_spacing_tolerance': 0.07, 'coarse_alpha': 0.3, 'coarse_min_consistent': 3,
            'min_fine_px': 42.0,       # 2026-11-25: cuAprilTag PnP breaks below ~42 px (>0.82 m); coarse handles far range
        }
        for k, v in p.items():
            self.declare_parameter(k, v)
        self.c = {k: self.get_parameter(k).value for k in p}

        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        # own thread: lookup_transform() with a timeout inside on_tags() would otherwise block the
        # single-threaded executor that also feeds /tf, so the buffer falls behind (seen 2026-10-14).
        self.tf_listener = TransformListener(self.tf, self, spin_thread=True)

        self.est = None            # (x, y, yaw) of the target in fixed_frame
        self.leg_dir = None        # unit vector right->left leg in fixed_frame (for one-tag frames)
        self.consistent = 0
        self.last_seen = None      # monotonic time of the last accepted measurement
        self.seen_at = None        # robot (x, y) in fixed_frame at that moment
        self.last_spacing = None
        self.last_ntags = 0
        self.rejects = 0
        self.tf_age = None
        self.visible_ts = {}       # tag_id -> monotonic time last decoded (avoids empty 30 Hz frames wiping visible)
        self.dropped = 0           # tag messages whose transform never became available
        self.tag_lag = None        # s between image capture and processing (last message)
        # Tag messages are only queued in the callback and processed in on_timer() once TF has
        # data for their stamp: never block a callback waiting for TF (2026-10-14: blocking
        # lookups starved the executor and the TF buffer ran 1-2 s behind).
        self.pending = collections.deque(maxlen=20)
        self.P = None              # rectified projection (fx, fy, cx, cy) from camera_info_rect
        self.coarse, self.coarse_n, self.coarse_seen, self.coarse_spacing, self.coarse_rejects = None, 0, None, None, 0
        self.recent_lw = None      # (monotonic_t, (x, y, z)) in fixed_frame for pairing alternating-frame tags (<0.25 s)
        self.recent_rw = None

        self.pub = self.create_publisher(PoseStamped, 'detected_dock_pose', 10)
        self.pub_status = self.create_publisher(String, 'pallet_finder/status', 10)
        self.create_subscription(AprilTagDetectionArray, 'tag_detections', self._on_detections, 10)
        self.create_timer(1.0 / self.c['publish_rate'], self.on_timer)
        self.pub_coarse = self.create_publisher(PoseStamped, 'detected_dock_pose_coarse', 10)
        self.create_subscription(CameraInfo, 'camera/camera_info_rect', self._on_info, 1)
        self.create_service(Trigger, 'pallet_finder/reset', self._on_reset)
        self.get_logger().info(
            'pallet_finder up: tags L%d R%d spacing %.3f depth %.3f frame %s'
            % (self.c['tag_left_id'], self.c['tag_right_id'], self.c['tag_spacing'],
               self.c['drive_in_depth'], self.c['fixed_frame']))

    def _on_detections(self, msg):
        now = time.monotonic()
        for d in msg.detections:
            self.visible_ts[d.id] = now
        self.pending.append(msg)

    # ---------------------------------------------------------------- coarse (pixel) estimate
    def _on_info(self, msg):
        if msg.p[0] > 0:
            self.P = (msg.p[0], msg.p[5], msg.p[2], msg.p[6])

    def _on_reset(self, req, res):
        self.est, self.consistent, self.leg_dir, self.last_seen, self.seen_at = None, 0, None, None, None
        self.coarse, self.coarse_n, self.coarse_seen = None, 0, None
        self.recent_lw, self.recent_rw = None, None
        self.visible_ts.clear()
        self.pending.clear()
        res.success, res.message = True, 'estimates cleared'
        self.get_logger().info('reset: estimates cleared')
        return res

    def _pixel_point(self, d):
        """Tag centre in the camera optical frame from pixels only (no PnP)."""
        if self.P is None:
            return None
        fx, fy, cx, cy = self.P
        c = [(p.x, p.y) for p in d.corners]
        vert = []
        for i in range(4):
            dx, dy = c[(i + 1) % 4][0] - c[i][0], c[(i + 1) % 4][1] - c[i][1]
            if abs(dy) > abs(dx):                       # classify by direction, not by corner index
                vert.append(math.hypot(dx, dy))
        if len(vert) != 2 or min(vert) < 8.0:
            return None
        raw_px = sum(vert) / 2.0
        # 2026-11-25 4-point tape calibration (30/60/90/100 cm): MJPEG blur shrinks small (<52 px) tags
        # by up to ~2.3 px at 33 px (1.0 m), causing +7.5 cm overestimate; compensating brings 30..100 cm within +-8 mm.
        eff_px = raw_px + max(0.0, (52.0 - raw_px) * 0.125)
        z = fy * self.c['tag_size'] / eff_px
        return ((d.center.x - cx) / fx * z, (d.center.y - cy) / fy * z, z)

    def _pair_world_legs(self, msg, tf):
        now = time.monotonic()
        tags = {d.id: d for d in msg.detections}
        dl, dr = tags.get(self.c['tag_left_id']), tags.get(self.c['tag_right_id'])
        if dl is not None:
            pl = self._pixel_point(dl)
            if pl is not None:
                self.recent_lw = (now, _transform_point(tf, pl))
        if dr is not None:
            pr = self._pixel_point(dr)
            if pr is not None:
                self.recent_rw = (now, _transform_point(tf, pr))
        if dl is None and dr is None:
            return None, None
        lw = self.recent_lw[1] if (self.recent_lw and now - self.recent_lw[0] <= 0.25) else None
        rw = self.recent_rw[1] if (self.recent_rw and now - self.recent_rw[0] <= 0.25) else None
        return lw, rw

    def on_coarse(self, msg, tf):
        Lw, Rw = self._pair_world_legs(msg, tf)
        if Lw is None or Rw is None:
            return
        dx, dy = Lw[0] - Rw[0], Lw[1] - Rw[1]
        spacing = math.hypot(dx, dy)
        self.coarse_spacing = spacing
        if abs(spacing - self.c['tag_spacing']) > self.c['coarse_spacing_tolerance']:
            self.coarse_rejects += 1
            return
        u = (dx / spacing, dy / spacing)
        n = (u[1], -u[0])
        mid = ((Lw[0] + Rw[0]) / 2.0, (Lw[1] + Rw[1]) / 2.0)
        d, lo = self.c['drive_in_depth'], self.c['lateral_offset']
        meas = (mid[0] + d * n[0] + lo * u[0], mid[1] + d * n[1] + lo * u[1], math.atan2(n[1], n[0]))
        if self.coarse is None or math.hypot(meas[0] - self.coarse[0], meas[1] - self.coarse[1]) > self.c['reset_jump']:
            self.coarse, self.coarse_n = meas, 1
        else:
            a = self.c['coarse_alpha']
            self.coarse = (self.coarse[0] + a * (meas[0] - self.coarse[0]),
                           self.coarse[1] + a * (meas[1] - self.coarse[1]),
                           _wrap(self.coarse[2] + a * _wrap(meas[2] - self.coarse[2])))
            self.coarse_n += 1
        self.coarse_seen = time.monotonic()

    # ---------------------------------------------------------------- measurements
    def _drain(self):
        """Process queued tag messages, oldest first, as soon as TF covers their stamp."""
        now = self.get_clock().now()
        while self.pending:
            msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            age = (now - stamp).nanoseconds * 1e-9
            if self.tf.can_transform(self.c['fixed_frame'], msg.header.frame_id, stamp):
                self.pending.popleft()
                self.tag_lag = age
                tf = self.tf.lookup_transform(self.c['fixed_frame'], msg.header.frame_id, stamp)
                self.on_coarse(msg, tf)
                self.on_tags(msg, tf)
            elif age > 1.5:
                self.pending.popleft()
                self.dropped += 1
                self.get_logger().warn('dropped a tag message %.2f s old: no TF %s <- %s for its stamp'
                                       % (age, self.c['fixed_frame'], msg.header.frame_id),
                                       throttle_duration_sec=2.0)
            else:
                break                          # newer messages are newer still - wait for TF

    @staticmethod
    def _mean_vert_px(d):
        c = [(p.x, p.y) for p in d.corners]
        v = [math.hypot(c[(i + 1) % 4][0] - c[i][0], c[(i + 1) % 4][1] - c[i][1])
             for i in range(4) if abs(c[(i + 1) % 4][1] - c[i][1]) > abs(c[(i + 1) % 4][0] - c[i][0])]
        return sum(v) / len(v) if len(v) == 2 else 0.0

    def on_tags(self, msg, tf):
        Lw, Rw = self._pair_world_legs(msg, tf)
        if Lw is None and Rw is None:
            return
        half = self.c['tag_spacing'] / 2.0

        if Lw and Rw:
            dx, dy = Lw[0] - Rw[0], Lw[1] - Rw[1]
            spacing = math.hypot(dx, dy)
            self.last_spacing = spacing
            if abs(spacing - self.c['tag_spacing']) > self.c['spacing_tolerance']:
                self.rejects += 1
                self.get_logger().warn('rejected: tag spacing %.3f m (expected %.3f)'
                                       % (spacing, self.c['tag_spacing']), throttle_duration_sec=2.0)
                return
            u = (dx / spacing, dy / spacing)
            mid = ((Lw[0] + Rw[0]) / 2.0, (Lw[1] + Rw[1]) / 2.0)
            self.leg_dir = u
            self.consistent += 1
            ntags = 2
        else:
            # One tag only: do NOT update the estimate. 2026-11-16: single-tag PnP + remembered leg
            # direction dragged the target 13-16 cm / 46 deg while the robot merely rotated (the coarse
            # estimate stayed within 1.3 cm, so odometry was fine) and made docking_pid abort at the
            # entry gate. The last two-tag estimate stays fixed in odom (it is then held exactly like
            # BLIND_HOLD, which odometry supports).
            self.last_ntags = 1
            return

        n = (u[1], -u[0])                     # leg line normal pointing INTO the shelf
        d, lo = self.c['drive_in_depth'], self.c['lateral_offset']
        meas = (mid[0] + d * n[0] + lo * u[0], mid[1] + d * n[1] + lo * u[1], math.atan2(n[1], n[0]))

        if self.est is None or math.hypot(meas[0] - self.est[0], meas[1] - self.est[1]) > self.c['reset_jump']:
            if self.est is not None:
                self.get_logger().info('estimate reset (jump > %.2f m)' % self.c['reset_jump'])
            if ntags < 2:
                return
            self.est = meas
            self.consistent = 1
        else:
            a = self.c['filter_alpha']
            self.est = (self.est[0] + a * (meas[0] - self.est[0]),
                        self.est[1] + a * (meas[1] - self.est[1]),
                        _wrap(self.est[2] + a * _wrap(meas[2] - self.est[2])))
        self.last_ntags = ntags
        self.last_seen = time.monotonic()
        self.seen_at = self._robot_xy()

    # ---------------------------------------------------------------- output
    def _robot_xy(self):
        try:
            tf = self.tf.lookup_transform(self.c['fixed_frame'], self.c['base_frame'], Time())
            self.tf_age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
            return (tf.transform.translation.x, tf.transform.translation.y, _yaw_of(tf))
        except TransformException:
            self.tf_age = None
            return None

    def on_timer(self):
        self._drain()
        now = time.monotonic()
        robot = self._robot_xy()
        mode, travel = 'NO_SHELF', None
        if self.est is not None and self.consistent >= self.c['min_consistent'] and self.last_seen is not None:
            age = now - self.last_seen
            if age <= self.c['max_tag_age']:
                mode = 'TRACKING'
            else:
                if robot is not None and self.seen_at is not None:
                    travel = math.hypot(robot[0] - self.seen_at[0], robot[1] - self.seen_at[1])
                if travel is not None and travel <= self.c['blind_max_travel'] and age <= self.c['blind_max_time']:
                    mode = 'BLIND_HOLD'
                else:
                    mode = 'LOST'
                    self.est, self.consistent, self.leg_dir = None, 0, None
        elif self.est is not None:
            mode = 'ACQUIRING'

        st = {'mode': mode, 'tags': self.last_ntags,
              'visible': sorted(tid for tid, ts in self.visible_ts.items() if now - ts < 2.0), 'rejects': self.rejects, 'dropped': self.dropped,
              'spacing': None if self.last_spacing is None else round(self.last_spacing, 3),
              'tag_lag': None if self.tag_lag is None else round(self.tag_lag, 2),
              'tf_age': None if self.tf_age is None else round(self.tf_age, 3)}
        coarse_ok = (self.coarse is not None and self.coarse_n >= self.c['coarse_min_consistent']
                     and self.coarse_seen is not None and now - self.coarse_seen <= self.c['max_tag_age'] + 0.2)
        st['coarse'] = {'ok': coarse_ok, 'n': self.coarse_n, 'rejects': self.coarse_rejects,
                        'spacing': None if self.coarse_spacing is None else round(self.coarse_spacing, 3)}
        if coarse_ok:
            pc = PoseStamped()
            pc.header.stamp = self.get_clock().now().to_msg()
            pc.header.frame_id = self.c['fixed_frame']
            pc.pose.position.x, pc.pose.position.y = self.coarse[0], self.coarse[1]
            pc.pose.orientation.z, pc.pose.orientation.w = math.sin(self.coarse[2] / 2.0), math.cos(self.coarse[2] / 2.0)
            self.pub_coarse.publish(pc)
            if robot is not None:
                dx, dy = self.coarse[0] - robot[0], self.coarse[1] - robot[1]
                c, s = math.cos(robot[2]), math.sin(robot[2])
                st['coarse'].update({'ahead': round(c * dx + s * dy, 3), 'left': round(-s * dx + c * dy, 3),
                                     'yaw_deg': round(math.degrees(_wrap(self.coarse[2] - robot[2])), 1)})
        if mode in ('TRACKING', 'BLIND_HOLD'):
            ps = PoseStamped()
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.header.frame_id = self.c['fixed_frame']
            ps.pose.position.x, ps.pose.position.y = self.est[0], self.est[1]
            ps.pose.orientation.z = math.sin(self.est[2] / 2.0)
            ps.pose.orientation.w = math.cos(self.est[2] / 2.0)
            self.pub.publish(ps)
            if robot is not None:
                # target expressed in the robot frame: ahead / left / yaw error
                dx, dy = self.est[0] - robot[0], self.est[1] - robot[1]
                c, s = math.cos(robot[2]), math.sin(robot[2])
                st.update({'ahead': round(c * dx + s * dy, 3), 'left': round(-s * dx + c * dy, 3),
                           'yaw_deg': round(math.degrees(_wrap(self.est[2] - robot[2])), 1)})
            if travel is not None:
                st['blind_travel'] = round(travel, 3)
        self.pub_status.publish(String(data=json.dumps(st)))


def main():
    rclpy.init()
    node = PalletFinder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
