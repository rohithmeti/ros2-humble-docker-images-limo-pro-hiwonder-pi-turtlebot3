#!/usr/bin/env python3
"""wifi_monitor.py - lightweight per-robot Wi-Fi health reporter.

Deployed identically to all 4 AMRs (limo1, limo2, hiwonder1, hiwonder2).

Originally parsed /proc/net/wireless directly (visible from inside every one
of these containers - they all run with the host network namespace, no extra
binary needed). Switched to shelling out to `iw dev <iface> link` instead:
/proc/net/wireless's "level"/"noise" columns turned out to be driver-
dependent - the Hiwonders' Broadcom driver reports them pre-converted to
dBm (matched `iw` closely: -59 vs -57, -53 vs -52), but the Limos' Wi-Fi
driver reports "level" as a small positive number (42, 45) that is NOT dBm
at all, silently giving nonsense "signal_dbm: 42.0" readings. `iw` (nl80211)
gave correct, mutually-comparable dBm on all 4 robots (-58/-55/-58/-54), so
that's the source of truth here even though it costs one subprocess call
per sample instead of a plain file read. `iw` was not installed in any of
the 4 containers - now is (small package, no other deps pulled in).

Publishes std_msgs/String (JSON) on /<ns>/wifi_signal at ~1 Hz:
  {"iface": "wlan0", "signal_dbm": -58, "rx_mbps": 390.0, "tx_mbps": 351.0, "ts": 1789...}

Point of this: correlate signal/bitrate against the rmf_watchdog
HEARTBEAT LOST timestamps to answer "is it signal strength, or something
else" rather than guessing from a single snapshot.
"""
import argparse, json, time, re, sys, subprocess
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

IFACE_DEFAULT = 'wlan0'


def read_iw_link(iface):
    try:
        out = subprocess.run(['iw', 'dev', iface, 'link'],
                              capture_output=True, text=True, timeout=2).stdout
    except Exception:
        return None
    if 'Not connected' in out or not out.strip():
        return None
    data = {'iface': iface, 'signal_dbm': None, 'rx_mbps': None, 'tx_mbps': None}
    m = re.search(r'signal:\s*(-?\d+)', out)
    if m: data['signal_dbm'] = int(m.group(1))
    m = re.search(r'rx bitrate:\s*([\d.]+)', out)
    if m: data['rx_mbps'] = float(m.group(1))
    m = re.search(r'tx bitrate:\s*([\d.]+)', out)
    if m: data['tx_mbps'] = float(m.group(1))
    if data['signal_dbm'] is None:
        return None
    return data


class WifiMonitor(Node):
    def __init__(self, ns, iface, rate_hz):
        super().__init__('wifi_monitor')
        self.ns = ns
        self.iface = iface
        self.pub = self.create_publisher(String, f'/{ns}/wifi_signal', 10)
        self.last_missing_warn = 0.0
        self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(
            f"wifi_monitor up for '{ns}' - reading {iface} via `iw` "
            f"at {rate_hz} Hz -> /{ns}/wifi_signal")

    def _tick(self):
        data = read_iw_link(self.iface)
        if data is None:
            now = time.time()
            if now - self.last_missing_warn > 30.0:
                self.get_logger().warn(
                    f"`iw dev {self.iface} link` gave no usable data - "
                    f"interface down, disassociated, or wrong iface given")
                self.last_missing_warn = now
            return
        data['ts'] = time.time()
        msg = String()
        msg.data = json.dumps(data)
        self.pub.publish(msg)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--ns', required=True, help='robot namespace, e.g. hiwonder1 / limo1')
    p.add_argument('--iface', default=IFACE_DEFAULT)
    p.add_argument('--rate', type=float, default=1.0, help='Hz')
    args = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = WifiMonitor(args.ns, args.iface, args.rate)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
