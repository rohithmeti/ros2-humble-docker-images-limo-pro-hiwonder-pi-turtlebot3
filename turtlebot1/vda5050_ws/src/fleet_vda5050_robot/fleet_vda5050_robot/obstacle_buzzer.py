"""Obstacle buzzer - runs ON each robot next to the VDA 5050 node (2026-10-28).

While the robot is on a Nav2 goal and something is within `stop_distance_m` in the direction it is driving (also
sideways for the mecanum Hiwonders), it sounds a CONTINUOUS alarm until the path is clear again:
  * hiwonder  - buzzer of the Hiwonder controller board: hiwonder_msgs/BuzzerState on /<ns>/hiwonder_driver/set_buzzer
                (needs the `set_buzzer` subscription enabled in hiwonder_driver_node.py), 1 s bursts back to back
  * turtlebot - OpenCR buzzer: turtlebot3_msgs/srv/Sound on /<ns>/sound, repeated
  * limo      - the Limo has no buzzer: its two speakers (USB sound card) loop alarm + "Move away! Move away!"
                (sounds/alert_voice.wav, stereo 48 kHz) through libasound (ctypes, nothing to install); the speaker
                volume is set at start (it boots at 0 %).
Everything is local to the robot: it keeps working when the Wi-Fi or the laptop is down. Nav2 is not changed.
Config: the `buzzer:` section of config/<robot>.yaml (same file as the VDA 5050 node).
"""
import ctypes
import math
import os
import threading
import time
import wave

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

DEFAULTS = {
    'enabled': True,
    'backend': 'limo',            # limo | hiwonder | turtlebot
    'stop_distance_m': 0.45,      # obstacle closer than this to the robot centre (base frame) ...
    'cone_deg': 30.0,             # ... within +- this angle of the travel direction
    'ignore_closer_m': 0.12,      # lidar hits closer than this are the robot itself
    'min_speed': 0.03,            # commanded m/s that counts as "driving"
    'remember_dir_s': 120.0,      # stopped in front of an obstacle: keep using the last travel direction this long
    'persist_s': 0.3,             # obstacle must be seen this long before the alarm starts (filters scan noise)
    'clear_s': 0.5,               # path clear this long -> alarm stops
    # limo speaker
    'alsa_device': 'plughw:CARD=Device,DEV=0',
    'mixer_card': 'hw:CARD=Device',
    'mixer_control': 'Speaker',
    'volume_percent': 100,
    'sound_file': 'alert_voice.wav',
    # hiwonder buzzer: bursts of beeps, sent back to back while the obstacle stays
    'freq': 2700, 'on_time': 0.15, 'off_time': 0.05, 'burst_s': 1.0,
    # turtlebot buzzer (turtlebot3_msgs/srv/Sound: 1 ON, 2 LOW_BATTERY, 3 ERROR), repeated every repeat_s
    'sound_value': 3, 'repeat_s': 1.2,
}
ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)


def _norm(a):
    return math.atan2(math.sin(a), math.cos(a))


def nearest_in_cone(ranges, angle_min, angle_inc, laser_xyyaw, direction, cone, ignore_closer, max_dist):
    """Closest lidar point (distance from the robot centre, bearing in the base frame) inside the cone around
    `direction`, or None. laser_xyyaw = pose of the lidar in the base frame (x, y, yaw)."""
    lx, ly, lyaw = laser_xyyaw
    best = None
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < ignore_closer:
            continue
        a = lyaw + angle_min + i * angle_inc
        x, y = lx + r * math.cos(a), ly + r * math.sin(a)
        d = math.hypot(x, y)
        if d > max_dist:
            continue
        b = math.atan2(y, x)
        if abs(_norm(b - direction)) <= cone and (best is None or d < best[0]):
            best = (d, b)
    return best


class AlsaPlayer:
    """Plays a 16-bit WAV through libasound (no aplay needed; works inside the Limo container)."""

    def __init__(self, device, log):
        self.device, self.log = device.encode(), log
        self.lib = ctypes.cdll.LoadLibrary('libasound.so.2')
        self.lib.snd_pcm_writei.restype = ctypes.c_long

    def play(self, path, keep_going=None):
        """Plays `path` once, or - with keep_going - again and again without a gap while keep_going() is true.
        Stops within ~50 ms when keep_going() turns false."""
        with wave.open(path, 'rb') as w:
            ch, rate, data = w.getnchannels(), w.getframerate(), w.readframes(w.getnframes())
        pcm = ctypes.c_void_p()
        rc = self.lib.snd_pcm_open(ctypes.byref(pcm), self.device, 0, 0)        # 0 = playback, blocking
        if rc < 0:
            self.log.warning(f'speaker: snd_pcm_open {self.device.decode()} failed ({rc})')
            return False
        try:
            self.lib.snd_pcm_set_params(pcm, 2, 3, ch, rate, 1, 100000)         # S16_LE, RW_INTERLEAVED, 0.1 s buffer
            frames, step = len(data) // (2 * ch), 2048
            while True:
                off = 0
                while off < frames:
                    if keep_going is not None and not keep_going():
                        self.lib.snd_pcm_drop(pcm)                              # stop now, not after the buffer
                        return True
                    n = min(step, frames - off)
                    w = self.lib.snd_pcm_writei(pcm, data[off * 2 * ch:(off + n) * 2 * ch], n)
                    if w < 0:
                        self.lib.snd_pcm_recover(pcm, int(w), 1)
                        continue
                    off += w
                if keep_going is None:
                    self.lib.snd_pcm_drain(pcm)
                    return True
        finally:
            self.lib.snd_pcm_close(pcm)

    def set_volume(self, card, control, percent):
        """Speaker volume via the ALSA mixer (the Limo USB speaker boots at 0 %)."""
        m, lib = ctypes.c_void_p(), self.lib
        if lib.snd_mixer_open(ctypes.byref(m), 0) < 0:
            return False
        try:
            if lib.snd_mixer_attach(m, card.encode()) < 0 or lib.snd_mixer_selem_register(m, None, None) < 0 \
                    or lib.snd_mixer_load(m) < 0:
                return False
            sid = ctypes.create_string_buffer(lib.snd_mixer_selem_id_sizeof())
            lib.snd_mixer_selem_id_set_index(sid, 0)
            lib.snd_mixer_selem_id_set_name(sid, control.encode())
            lib.snd_mixer_find_selem.restype = ctypes.c_void_p
            elem = lib.snd_mixer_find_selem(m, sid)
            if not elem:
                return False
            lo, hi = ctypes.c_long(), ctypes.c_long()
            lib.snd_mixer_selem_get_playback_volume_range(ctypes.c_void_p(elem), ctypes.byref(lo), ctypes.byref(hi))
            val = lo.value + (hi.value - lo.value) * max(0, min(100, percent)) // 100
            lib.snd_mixer_selem_set_playback_volume_all(ctypes.c_void_p(elem), ctypes.c_long(val))
            lib.snd_mixer_selem_set_playback_switch_all(ctypes.c_void_p(elem), 1)
            return True
        finally:
            lib.snd_mixer_close(m)


class ObstacleBuzzer(Node):
    def __init__(self):
        super().__init__('obstacle_buzzer')
        path = self.declare_parameter('config', '').value
        cfg = yaml.safe_load(open(path)) if path else {}
        robot = cfg.get('robot', {})
        self.ns = robot.get('name', 'robot')
        self.base_frame = robot.get('base_frame', f'{self.ns}_base_link')
        self.c = {**DEFAULTS, **(cfg.get('buzzer') or {})}
        nav_action = cfg.get('ros', {}).get('nav_action', f'/{self.ns}/navigate_to_pose')
        self.last_dir = None                # (direction rad, stamp)
        self.nav_active = False
        self.seen_since = None              # obstacle in the path since
        self.clear_since = None             # path clear since (while the alarm is on)
        self.alarm_since = None
        self.alarm = threading.Event()      # set = alarm sounding
        self.laser_pose = {}                # frame -> (x, y, yaw) in base frame
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.alert_pub = self.create_publisher(Bool, f'/{self.ns}/obstacle_alert', 10)
        self._setup_backend()
        threading.Thread(target=self._alarm_loop, daemon=True).start()
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(GoalStatusArray, f'{nav_action}/_action/status', self._on_status, status_qos)
        self.create_subscription(Twist, f'/{self.ns}/cmd_vel', self._on_cmd, 10)
        self.create_subscription(LaserScan, f'/{self.ns}/scan', self._on_scan, qos_profile_sensor_data)
        self.get_logger().info(
            f"obstacle buzzer up for {self.ns}: backend {self.c['backend']}, continuous alarm while an obstacle is < "
            f"{self.c['stop_distance_m']:.2f} m within +-{self.c['cone_deg']:.0f} deg of the travel direction "
            f"(only while on a Nav2 goal), stops {self.c['clear_s']:.1f} s after the path is clear"
            + ('' if self.c['enabled'] else ' - DISABLED in config'))

    # ------------------------------------------------------------------ sound backends
    def _setup_backend(self):
        b = self.c['backend']
        self.player = self.buzz_pub = self.sound_cli = None
        try:
            if b == 'limo':
                self.player = AlsaPlayer(self.c['alsa_device'], self.get_logger())
                self.sound_path = os.path.join(get_package_share_directory('fleet_vda5050_robot'), 'sounds',
                                               self.c['sound_file'])
                ok = self.player.set_volume(self.c['mixer_card'], self.c['mixer_control'], int(self.c['volume_percent']))
                self.get_logger().info(f"speaker volume {self.c['volume_percent']} %: {'set' if ok else 'NOT set'}")
            elif b == 'hiwonder':
                from hiwonder_msgs.msg import BuzzerState
                self.BuzzerState = BuzzerState
                self.buzz_pub = self.create_publisher(BuzzerState, f'/{self.ns}/hiwonder_driver/set_buzzer', 10)
            elif b == 'turtlebot':
                from turtlebot3_msgs.srv import Sound
                self.Sound = Sound
                self.sound_cli = self.create_client(Sound, f'/{self.ns}/sound')
        except Exception as e:  # missing message package / sound library: run, but say so
            self.get_logger().error(f'sound backend {b} not available: {e}')

    def _wait(self, seconds):
        """Sleep up to `seconds`; returns early (False) when the alarm is switched off."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if not self.alarm.is_set():
                return False
            time.sleep(0.05)
        return True

    def _alarm_loop(self):
        """Sounds the alarm for as long as self.alarm is set (own thread: never blocks the scan callback)."""
        b = self.c['backend']
        while rclpy.ok():
            if not self.alarm.wait(0.2):
                continue
            try:
                if b == 'limo' and self.player:
                    if not self.player.play(self.sound_path, keep_going=self.alarm.is_set):
                        self._wait(1.0)                                 # speaker busy / missing: retry in 1 s
                elif b == 'hiwonder' and self.buzz_pub:
                    on, off, burst = float(self.c['on_time']), float(self.c['off_time']), float(self.c['burst_s'])
                    m = self.BuzzerState()
                    m.freq, m.on_time, m.off_time, m.repeat = int(self.c['freq']), on, off, max(1, round(burst / (on + off)))
                    self.buzz_pub.publish(m)
                    self._wait(burst)
                elif b == 'turtlebot' and self.sound_cli:
                    if self.sound_cli.service_is_ready():
                        self.sound_cli.call_async(self.Sound.Request(value=int(self.c['sound_value'])))
                    self._wait(float(self.c['repeat_s']))
                else:
                    self._wait(1.0)
            except Exception as e:
                self.get_logger().warning(f'alarm: {e}')
                self._wait(1.0)

    # ------------------------------------------------------------------ inputs
    def _on_status(self, msg):
        self.nav_active = any(s.status in ACTIVE for s in msg.status_list)

    def _on_cmd(self, msg):
        if math.hypot(msg.linear.x, msg.linear.y) >= self.c['min_speed']:
            self.last_dir = (math.atan2(msg.linear.y, msg.linear.x), time.monotonic())

    def _laser(self, frame):
        if frame not in self.laser_pose:
            try:
                t = self.tf.lookup_transform(self.base_frame, frame, Time())
                q = t.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                self.laser_pose[frame] = (t.transform.translation.x, t.transform.translation.y, yaw)
                self.get_logger().info(f'lidar {frame} in {self.base_frame}: x {self.laser_pose[frame][0]:.2f} '
                                       f'y {self.laser_pose[frame][1]:.2f} yaw {math.degrees(yaw):.0f} deg')
            except Exception:
                return None
        return self.laser_pose[frame]

    def _on_scan(self, scan):
        now = time.monotonic()
        hit = None
        if self.c['enabled'] and self.nav_active and self.last_dir and now - self.last_dir[1] <= self.c['remember_dir_s']:
            lp = self._laser(scan.header.frame_id)
            if lp is not None:
                hit = nearest_in_cone(scan.ranges, scan.angle_min, scan.angle_increment, lp, self.last_dir[0],
                                      math.radians(self.c['cone_deg']), self.c['ignore_closer_m'],
                                      self.c['stop_distance_m'])
        if hit is not None:
            self.clear_since = None
            if self.seen_since is None:
                self.seen_since = now
            if not self.alarm.is_set() and now - self.seen_since >= self.c['persist_s']:
                self.alarm_since = now
                self.alarm.set()
                self.alert_pub.publish(Bool(data=True))
                self.get_logger().info(f'OBSTACLE {hit[0]:.2f} m at {math.degrees(hit[1]):+.0f} deg '
                                       f'(travel {math.degrees(self.last_dir[0]):+.0f} deg) - alarm ON')
            return
        self.seen_since = None
        if self.alarm.is_set():
            if self.clear_since is None:
                self.clear_since = now
            if now - self.clear_since >= self.c['clear_s']:
                self.alarm.clear()
                self.alert_pub.publish(Bool(data=False))
                self.get_logger().info(f'path clear - alarm OFF after {now - self.alarm_since:.1f} s')


def main():
    rclpy.init()
    node = ObstacleBuzzer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.alarm.clear()
        node.destroy_node()
        rclpy.try_shutdown()
