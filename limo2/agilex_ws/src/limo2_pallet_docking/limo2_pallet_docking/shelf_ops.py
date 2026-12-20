#!/usr/bin/env python3
"""shelf_ops - limo2 shelf PICK and DROP as two ROS 2 services, for RMF (or a person) to call.

  /<ns>/shelf_pick   std_srvs/Trigger   dock under the shelf, then raise the jack (lift the shelf)
  /<ns>/shelf_drop   std_srvs/Trigger   lower the jack, then reverse straight out from under the shelf
  /<ns>/shelf_stop   std_srvs/Trigger   abort the running operation now (zero velocity, child steps killed)
  /<ns>/shelf_ops/state  std_msgs/String (latched)  JSON: {"op", "step", "result", "detail", "t"}
      op: IDLE | PICK | DROP      step: CHECK | DOCK_STAGE | DOCK_APPROACH | JACK_UP | JACK_DOWN | UNDOCK | DONE
      result: RUNNING | SUCCESS | FAILED | STOPPED

PICK  (precondition: robot within ~0.5-1.1 m in front of the shelf, a leg tag in view, jack DOWN '0')
  1. check   jack_state == '0', pallet_finder running, no other op running
  2. dock    shelf_stage (search, stage, relock)  -> docking_pid (PID drive-in)   [existing nodes]
  3. lift    /<ns>/jack_up (jack_server, stops on the TOP limit switch)          -> jack_state '1'
  -> success=True only if all three succeeded. A failed dock never raises the jack.
DROP  (precondition: robot docked under a shelf at the drop place, jack UP '1')
  1. check   jack_state == '1'
  2. lower   /<ns>/jack_down (stops on the BOTTOM limit switch)                  -> jack_state '0'
  3. undock  shelf_undock: straight reverse 0.65 m on odom, no rotation          [existing node]
  -> success=True only if both succeeded. If lowering fails the robot does NOT move.

Both services BLOCK until the operation is finished (PICK ~20-60 s, DROP ~15 s): call them with a
generous timeout (>= 120 s). Only one operation at a time; a second call while busy fails at once.
Middleware-agnostic: child steps inherit this node's environment (rmw_zenoh_cpp or CycloneDDS).
Needs: jack_server (owns the ESP32 port), pallet_finder + AprilTag pipeline (bringup use_apriltag:=true),
Nav2 idle (no NavigateToPose goal active) - docking/undock publish /<ns>/cmd_vel directly.
Written 2026-12-13.
"""
import json
import os
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Failed(Exception):
    pass


class ShelfOps(Node):
    def __init__(self):
        super().__init__('shelf_ops')
        p = {
            'config_dir': '',                 # default: <share>/limo2_pallet_docking/config
            'stage_timeout': 100.0,           # s, shelf_stage (search + stage + relock)
            'approach_timeout': 60.0,         # s, docking_pid
            'undock_timeout': 45.0,           # s, shelf_undock
            'jack_timeout': 30.0,             # s, jack_server service call
            'settle_before_jack': 1.5,        # s standstill before lifting (jack_server refuses while moving)
            'jack_state_timeout': 3.0,        # s to see the expected /jack_state after a jack move
        }
        for k, v in p.items():
            self.declare_parameter(k, v)
        self.c = {k: self.get_parameter(k).value for k in p}
        if not self.c['config_dir']:
            from ament_index_python.packages import get_package_share_directory
            self.c['config_dir'] = os.path.join(get_package_share_directory('limo2_pallet_docking'), 'config')
        self.ns = self.get_namespace().rstrip('/') or '/limo2'

        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_state = self.create_publisher(String, 'shelf_ops/state', latched)
        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.jack_state = None
        self.jack_state_t = 0.0
        self.create_subscription(String, 'jack_state', self._on_jack_state, latched, callback_group=cb)
        self.cli_up = self.create_client(Trigger, 'jack_up', callback_group=cb)
        self.cli_down = self.create_client(Trigger, 'jack_down', callback_group=cb)
        self.create_service(Trigger, 'shelf_pick', self._srv_pick, callback_group=cb)
        self.create_service(Trigger, 'shelf_drop', self._srv_drop, callback_group=cb)
        self.create_service(Trigger, 'shelf_stop', self._srv_stop, callback_group=cb)

        self.busy = threading.Lock()
        self.child = None                    # running child step (subprocess.Popen)
        self.stop_req = False
        self.op = 'IDLE'
        self._state('IDLE', 'DONE', 'SUCCESS', 'shelf_ops up')
        self.get_logger().info('shelf_ops up: %s/shelf_pick, %s/shelf_drop, %s/shelf_stop (config %s)'
                               % (self.ns, self.ns, self.ns, self.c['config_dir']))

    # ------------------------------------------------------------------ helpers
    def _on_jack_state(self, msg):
        self.jack_state, self.jack_state_t = msg.data.strip(), time.monotonic()

    def _state(self, op, step, result, detail=''):
        self.op = op
        d = {'op': op, 'step': step, 'result': result, 'detail': detail, 't': round(time.time(), 1)}
        self.pub_state.publish(String(data=json.dumps(d)))
        text = '%s %s %s %s' % (op, step, result, detail)
        if result == 'FAILED':                # separate call sites: rclpy forbids one site at two severities
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)

    def _check_stop(self):
        if self.stop_req:
            raise Failed('stopped by shelf_stop')

    def _zero(self):
        for _ in range(3):
            self.pub_cmd.publish(Twist())
            time.sleep(0.03)

    def _run_step(self, executable, params_file, timeout, extra=()):
        """Run one existing node (ros2 run) to completion; return (ok, last RESULT line)."""
        self._check_stop()
        cmd = ['ros2', 'run', 'limo2_pallet_docking', executable, '--ros-args', '-r', '__ns:=' + self.ns,
               '--params-file', os.path.join(self.c['config_dir'], params_file), '-p', 'dry_run:=false']
        cmd += list(extra)
        self.child = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                      start_new_session=True)
        result, t0 = None, time.monotonic()
        try:
            for line in self.child.stdout:
                line = line.rstrip()
                if line.startswith('RESULT:'):
                    result = line
                if '[INFO]' in line or '[ERROR]' in line or line.startswith('RESULT:'):
                    self.get_logger().info('  %s| %s' % (executable, line.split(']: ', 1)[-1]))
                if time.monotonic() - t0 > timeout:
                    raise Failed('%s timeout %.0f s' % (executable, timeout))
            self.child.wait(timeout=5)
        except Failed:
            self._kill_child()
            raise
        finally:
            rc = self.child.returncode
            self.child = None
        self._check_stop()
        ok = result is not None and result.startswith('RESULT: DONE') and 'DRY RUN' not in result
        return ok, (result or 'no RESULT line (rc %s)' % rc)

    def _kill_child(self):
        ch = self.child
        if ch is not None and ch.poll() is None:
            try:
                os.killpg(ch.pid, signal.SIGINT)        # the steps publish zero velocity on SIGINT
                ch.wait(timeout=5)
            except Exception:
                try:
                    os.killpg(ch.pid, signal.SIGKILL)
                except Exception:
                    pass
        self._zero()

    def _jack(self, client, want, what):
        self._check_stop()
        if not client.wait_for_service(timeout_sec=3.0):
            raise Failed('%s service %s not available - is jack_server running?' % (what, client.srv_name))
        fut = client.call_async(Trigger.Request())
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > self.c['jack_timeout']:
                raise Failed('%s: no reply within %.0f s' % (what, self.c['jack_timeout']))
            time.sleep(0.05)
        res = fut.result()
        if not res.success:
            raise Failed('%s refused/failed: %s' % (what, res.message))
        t0 = time.monotonic()                 # confirm through the latched state topic
        while time.monotonic() - t0 < self.c['jack_state_timeout']:
            if self.jack_state == want:
                return res.message
            time.sleep(0.05)
        raise Failed("%s reported success but /jack_state is '%s', expected '%s'" % (what, self.jack_state, want))

    def _check_finder_params(self):
        """pallet_finder reads its yaml only at startup. 2026-12-13: drive_in_depth was changed in the file
        but the running finder still used the old value, the robot docked too deep and the shelf tipped on
        lift. Refuse to dock unless the live values equal the config file."""
        import yaml
        cfg = yaml.safe_load(open(os.path.join(self.c['config_dir'], 'pallet_finder.yaml')))
        cfg = next(iter(cfg.values()))['ros__parameters']
        bad = []
        for key in ('drive_in_depth', 'lateral_offset', 'tag_spacing', 'tag_size', 'tag_left_id', 'tag_right_id'):
            if key not in cfg:
                continue
            out = subprocess.run(['ros2', 'param', 'get', self.ns + '/pallet_finder', key],
                                 capture_output=True, text=True, timeout=15).stdout.strip()
            live = out.split(':', 1)[-1].strip() if 'value is' in out else None
            try:
                same = live is not None and abs(float(live) - float(cfg[key])) < 1e-6
            except ValueError:
                same = False
            if not same:
                bad.append('%s file=%s live=%s' % (key, cfg[key], live))
        if bad:
            raise Failed('pallet_finder runs with different parameters than its config file - restart it: '
                         + '; '.join(bad))

    def _need_jack(self, want):
        if self.jack_state is None:
            raise Failed('no /%s/jack_state received - is jack_server running?' % self.ns.strip('/'))
        if self.jack_state != want:
            raise Failed("jack_state is '%s', must be '%s' (%s)" % (
                self.jack_state, want, 'DOWN' if want == '0' else 'UP'))

    # ------------------------------------------------------------------ operations
    def _pick(self):
        self._state('PICK', 'CHECK', 'RUNNING')
        self._need_jack('0')
        if subprocess.run(['pgrep', '-f', 'limo2_pallet_docking/pallet_finder'],
                          stdout=subprocess.DEVNULL).returncode != 0:
            raise Failed('pallet_finder is not running (bringup with use_apriltag:=true starts it)')
        self._check_finder_params()
        self._state('PICK', 'DOCK_STAGE', 'RUNNING')
        subprocess.run(['ros2', 'service', 'call', self.ns + '/pallet_finder/reset', 'std_srvs/srv/Trigger'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=10)
        time.sleep(1.8)
        ok, res = self._run_step('shelf_stage', 'shelf_stage.yaml', self.c['stage_timeout'])
        if not ok:
            raise Failed('staging: ' + res)
        self._state('PICK', 'DOCK_APPROACH', 'RUNNING', res)
        ok, res = self._run_step('docking_pid', 'docking_pid.yaml', self.c['approach_timeout'])
        if not ok:
            raise Failed('docking: ' + res)
        self._state('PICK', 'JACK_UP', 'RUNNING', res)
        time.sleep(self.c['settle_before_jack'])
        msg = self._jack(self.cli_up, '1', 'jack_up')
        return 'docked and lifted (%s)' % msg

    def _drop(self):
        self._state('DROP', 'CHECK', 'RUNNING')
        self._need_jack('1')
        self._state('DROP', 'JACK_DOWN', 'RUNNING')
        msg = self._jack(self.cli_down, '0', 'jack_down')
        self._state('DROP', 'UNDOCK', 'RUNNING', msg)
        ok, res = self._run_step('shelf_undock', 'shelf_undock.yaml', self.c['undock_timeout'])
        if not ok:
            raise Failed('undock (shelf is down, robot may still be under it): ' + res)
        return 'lowered and undocked (%s)' % res

    def _serve(self, name, fn, response):
        if not self.busy.acquire(blocking=False):
            response.success, response.message = False, 'busy: %s already running' % self.op
            return response
        self.stop_req = False
        try:
            detail = fn()
            self._state(name, 'DONE', 'SUCCESS', detail)
            response.success, response.message = True, detail
        except Failed as e:
            self._zero()
            result = 'STOPPED' if self.stop_req else 'FAILED'
            self._state(name, 'DONE', result, str(e))
            response.success, response.message = False, '%s: %s' % (result, e)
        except Exception as e:                 # never leave the robot driving on a bug
            self._kill_child()
            self._state(name, 'DONE', 'FAILED', 'internal error: %r' % e)
            response.success, response.message = False, 'internal error: %r' % e
        finally:
            self.busy.release()
        return response

    def _srv_pick(self, req, response):
        return self._serve('PICK', self._pick, response)

    def _srv_drop(self, req, response):
        return self._serve('DROP', self._drop, response)

    def _srv_stop(self, req, response):
        self.stop_req = True
        self._kill_child()
        response.success = True
        response.message = 'stop requested (%s)' % ('was ' + self.op if self.busy.locked() else 'nothing running')
        return response


def main():
    # own SIGINT handling: Ctrl-C must still be able to publish the final zero velocity
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # Refuse to run twice: with two servers on one service name EVERY call is executed by both
    # (2026-12-13: a stale instance ran a second jack_up -> jack homed down and up again).
    probe = rclpy.create_node('shelf_ops_probe')
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
        rclpy.spin_once(probe, timeout_sec=0.2)
    ns = probe.get_namespace().rstrip('/')
    taken = [n for n, _ in probe.get_service_names_and_types() if n.endswith('/shelf_pick')]
    probe.destroy_node()
    if taken:
        print('shelf_ops: another instance already serves %s - not starting' % taken, flush=True)
        rclpy.try_shutdown()
        raise SystemExit(1)
    node = ShelfOps()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *a: stop.set())
    signal.signal(signal.SIGINT, lambda *a: stop.set())
    try:
        while rclpy.ok() and not stop.is_set():   # short spins so SIGINT/SIGTERM are always handled
            ex.spin_once(timeout_sec=0.5)
    finally:
        node.stop_req = True
        node._kill_child()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
