#!/bin/bash
# robot_zenoh.sh start|stop|status  (runs ON the robot; deployed by Fleet_Zenoh.sh from the laptop)
#
# Per-host Zenoh topology (official rmw_zenoh layout):
#   * this robot runs its OWN rmw_zenohd, which connects out to the laptop's router;
#   * every ROS node here uses the DEFAULT session config (peer -> tcp/localhost:7447),
#     so intra-robot traffic (lifecycle/bond services, TF, scan, cmd_vel) never leaves the robot;
#   * only robot<->laptop traffic crosses Wi-Fi, over the router-to-router link, which
#     reconnects by itself after any drop.
# Config comes from env vars set by Fleet_Zenoh.sh (defaults = limo1 in its container).

NS="${ROBOT_NS:-limo1}"
WS="${WS_DIR:-/workspace}"
ZWS="${ZENOH_WS:-/root/ws_rmw_zenoh_0111}"
BRINGUP_PKG="${BRINGUP_PKG:-limo_bringup}"
BRINGUP_LAUNCH="${BRINGUP_LAUNCH:-limo_start.launch.py}"
NAV_PKG="${NAV_PKG:-limo_bringup}"
NAV_LAUNCH="${NAV_LAUNCH:-${NS}_navigation.launch.py}"
WATCHDOG="${WATCHDOG:-}"              # empty = don't start a watchdog
PAYLOAD_SERVER="${PAYLOAD_SERVER:-}"  # empty = none; limo2: ~/esp32_jack/jack_server.py (screw jack)
FLEET="${FLEET_NAME:-limo_fleet}"
LAPTOP="${LAPTOP_ROUTER:-tcp/LAPTOP_IP:7447}"
NAV_READY="${NAV_READY:-1}"            # how many lifecycle managers must report active
EXTRA_ENV="${EXTRA_ENV:-}"            # e.g. "MACHINE_TYPE=MentorPi_Mecanum LIDAR_TYPE=LD19 need_compile=True"
# 2026-11-29 "Zenoh select" mode: ZENOH_SELECT=1 puts an access-control allow-list on this router's Wi-Fi link,
# so only what Open-RMF needs crosses Wi-Fi (ZSEL_KEYS + this robot's own /tf, /tf_static up). Everything else -
# scan, costmaps, Nav2 internals, other robots' TF - stays on localhost. Discovery (ROS graph) still crosses.
ZSELECT="${ZENOH_SELECT:-0}"
ZSEL_KEYS="${ZSEL_KEYS:-}"            # space-separated topic/service/action names without leading '/', set by Fleet_Zenoh.sh
LOGDIR="$WS/zenoh_logs"
MATCH='rmw_zenohd|ros2 launch|component_container|ekf_node|nav2_|amcl|controller_server|planner_server|bt_navigator|behavior_server|waypoint_follower|velocity_smoother|lifecycle_manager|map_server|costmap_filter_info_server|ydlidar_ros2_driver_node|ldlidar|limo_base|hiwonder_driver|odom_publisher|robot_state_publisher|joint_state_publisher|rmf_watchdog|turtlebot3_ros|ld08_driver|jack_server'

env_setup() {
  source /opt/ros/humble/setup.bash
  source "$ZWS/install/setup.bash"
  source "$WS/install/setup.bash"
  unset ZENOH_SESSION_CONFIG_URI ZENOH_ROUTER_CONFIG_URI
  # Nodes are CLIENTS of this robot's own router (localhost), not a peer mesh: the default
  # peer mode gossips between all ~20 nodes and deadlocked a node at startup on limo2
  # (rx threads stuck in Gossip::link_states / Face::send_declare). The router below
  # sets its own override inline, so this only applies to the ROS nodes.
  export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/localhost:7447"];scouting/multicast/enabled=false'
  export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
  [ -n "$EXTRA_ENV" ] && export $EXTRA_ENV
}

# All ROS/zenoh pids of this robot's stack, never this script itself.
# Zombies (<defunct>, stat Z) are already dead - some containers' PID 1 never reaps them.
pids() { ps -eo pid=,stat=,cmd= | awk '$2 !~ /^Z/' | grep -E "$MATCH" | grep -vE 'grep|robot_zenoh.sh' | awk '{print $1}'; }

stop() {
  local p; p=$(pids)
  [ -z "$p" ] && { echo "[$NS] stop: nothing running"; return 0; }
  kill -INT $p 2>/dev/null           # SIGINT first so drivers (lidar motor) shut down cleanly
  for i in $(seq 1 20); do sleep 0.5; [ -z "$(pids)" ] && break; done
  p=$(pids); [ -n "$p" ] && kill -KILL $p 2>/dev/null && sleep 1
  if [ -z "$(pids)" ]; then echo "[$NS] stop: all stopped"; else
    echo "[$NS] stop: SURVIVORS"; ps -eo pid,cmd | grep -E "$MATCH" | grep -v grep; return 1; fi
}

active_count() { local n; n=$(grep -cs 'Managed nodes are active' "$LOGDIR/nav.log"); echo "${n:-0}"; }

# 2026-12-14: no-motion localization right after Nav2 is up. AMCL only updates when the robot moves, so after a
# restart its covariance stays high (0.5-0.75 measured) and the RMF adapter withholds the robot ("pose not trusted")
# -> RMF never moves it -> AMCL never converges (startup deadlock; operators broke it with pose resets).
# request_nomotion_update makes AMCL run a full sensor update without motion. Never blocks the start.
localize_nomotion() {
  timeout 25 python3 - "$NS" <<'PYEOF' 2>/dev/null || echo "[$NS]    no-motion localization: skipped (error)"
import sys, time, rclpy
from std_srvs.srv import Empty
from geometry_msgs.msg import PoseWithCovarianceStamped
ns = sys.argv[1]
rclpy.init(); n = rclpy.create_node('nomotion_localize_' + ns); cov = []
n.create_subscription(PoseWithCovarianceStamped, f'/{ns}/amcl_pose', lambda m: cov.append(m.pose.covariance[0]), 10)
names = [s for s, _ in n.get_service_names_and_types() if s.endswith('request_nomotion_update') and f'/{ns}/' in s + '/']
t0 = time.time()
while not names and time.time() - t0 < 5:
    rclpy.spin_once(n, timeout_sec=0.2)
    names = [s for s, _ in n.get_service_names_and_types() if s.endswith('request_nomotion_update') and f'/{ns}/' in s + '/']
if not names:
    print(f'[{ns}]    no-motion localization: AMCL service not found - skipped'); sys.exit()
c = n.create_client(Empty, names[0]); c.wait_for_service(timeout_sec=5)
rclpy.spin_once(n, timeout_sec=0.5); before = cov[-1] if cov else None
for _ in range(15):
    f = c.call_async(Empty.Request()); rclpy.spin_until_future_complete(n, f, timeout_sec=2); time.sleep(0.3)
for _ in range(10): rclpy.spin_once(n, timeout_sec=0.1)
after = cov[-1] if cov else None
fmt = lambda v: 'n/a' if v is None else f'{v:.3f}'
print(f'[{ns}]    no-motion localization: AMCL x-variance {fmt(before)} -> {fmt(after)} (adapter trusts < 0.5)')
PYEOF
}
wait_for() { for i in $(seq 1 "$3"); do grep -qE "$2" "$1" 2>/dev/null && return 0; sleep 1; done; return 1; }

# Interface of the route to the laptop (Wi-Fi), from the kernel table - the containers have no `ip` (host network).
wifi_iface() {
  python3 - "$(echo "$LAPTOP" | sed -E 's#^tcp/([^:]+):.*#\1#')" <<'PY'
import socket, struct, sys
dst = struct.unpack('<I', socket.inet_aton(sys.argv[1]))[0]; best = None
for line in open('/proc/net/route').read().splitlines()[1:]:
    f = line.split(); net, mask = int(f[1], 16), int(f[7], 16)
    if dst & mask == net and (best is None or bin(mask).count('1') > best[1]): best = (f[0], bin(mask).count('1'))
print(best[0] if best and best[0] != 'lo' else '')
PY
}

# 2026-11-30 (both Zenoh modes): data LEAVING over Wi-Fi is droppable. A reliable publisher (TF, feedback ...) used to make
# this router block on a congested link, close the link after wait_before_close (1 s), reconnect and re-send all
# declarations - every second, until the robot's heartbeat starved (both Hiwonders, 2026-11-30 15:31). With "drop" a bad
# link loses some samples instead. Only put/delete are affected: queries/replies (Nav2 goals, jack services) and
# discovery stay reliable. Localhost links are untouched.
wifi_qos() {
  local wifi; wifi=$(wifi_iface)
  [ -z "$wifi" ] && return 0
  printf ';qos/network=[{"id":"wifi_egress_drop","interfaces":["%s"],"messages":["put","delete"],"flows":["egress"],"key_exprs":["**"],"overwrite":{"congestion_control":"drop"}}]' "$wifi"
}

# Router config fragment for Zenoh select mode (ACL on the Wi-Fi interface; localhost links unrestricted).
# Default DENY + allow rules only. rmw_zenoh keys: "<domain>/<name>/<type>/<hash>"; latched topics (AdvancedPublisher)
# add "<key>/@adv/..." chunks that a plain ** never matches, hence the extra "/**/@adv/**" patterns.
select_acl() {
  python3 - "$(echo "$LAPTOP" | sed -E 's#^tcp/([^:]+):.*#\1#')" "$ZSEL_KEYS" "${ZSEL_DISCOVERY:-1}" <<'PY'
import json, socket, struct, sys
laptop, keys, disc = sys.argv[1], sys.argv[2].split(), sys.argv[3] == '1'
# interface of the route to the laptop, from the kernel table (containers have no `ip`; they share the host network)
dst = struct.unpack('<I', socket.inet_aton(laptop))[0]; best = None
for line in open('/proc/net/route').read().splitlines()[1:]:
    f = line.split()
    net, mask = int(f[1], 16), int(f[7], 16)
    if dst & mask == net and (best is None or bin(mask).count('1') > best[1]): best = (f[0], bin(mask).count('1'))
if not best or best[0] == 'lo':
    print('SELECT_ERROR no Wi-Fi route to the laptop'); sys.exit(0)
wifi = best[0]
def ke(base): return [f"0/{base}/**", f"0/{base}/**/@adv/**"]
ALL = ["put", "delete", "declare_subscriber", "query", "reply", "declare_queryable",
       "liveliness_token", "liveliness_query", "declare_liveliness_subscriber"]
LIVE = ["liveliness_token", "liveliness_query", "declare_liveliness_subscriber"]
# 2026-12-01 discovery filter: rmw_zenoh announces every entity as a liveliness token
#   @ros2_lv/<dom>/<zid>/<nid>/<id>/<MP|MS|SS|SC|NN>/<enclave>/<ns>/<node>/<%topic%name>/<type>/<hash>/<qos>
# ('/' in names -> '%'). Only the allowed names' tokens (and own /tf, /tf_static) cross Wi-Fi, so a (re)connect sends a
# handful of declarations instead of hundreds. Graph queries stay open (tiny). ZSEL_DISCOVERY=0 = old behaviour.
def lv(b):
    m = '%' + b.replace('/', '%')
    return [f"@ros2_lv/0/*/*/*/*/*/*/*/{m}/**", f"@ros2_lv/0/*/*/*/*/*/*/*/{m}%$*/**"]
graph_tokens = (["@/**"] + [k for b in keys + ["tf", "tf_static"] for k in lv(b)]) if disc else ["@ros2_lv/**", "@/**"]
rmf = [k for b in keys for k in ke(b)]
tf = ke("tf") + ke("tf_static")
acl = {"enabled": True, "default_permission": "deny",
  "rules": [
    {"id": "local_all", "messages": ALL, "flows": ["egress", "ingress"], "permission": "allow",
     "key_exprs": ["**", "**/@adv/**", "@/**", "@ros2_lv/**"]},
    {"id": "graph", "messages": ["liveliness_token"], "flows": ["egress", "ingress"], "permission": "allow",
     "key_exprs": graph_tokens},
    {"id": "graph_query", "messages": ["liveliness_query", "declare_liveliness_subscriber"], "flows": ["egress", "ingress"],
     "permission": "allow", "key_exprs": ["@ros2_lv/**", "@/**"]},
    {"id": "rmf", "messages": ALL, "flows": ["egress", "ingress"], "permission": "allow", "key_exprs": rmf},
    # own TF up only: data/cache replies out, the laptop's interest/queries in; other robots' TF never comes in
    {"id": "tf_up", "messages": ["put", "delete", "reply", "declare_queryable", "liveliness_token"],
     "flows": ["egress"], "permission": "allow", "key_exprs": tf},
    {"id": "tf_interest", "messages": ["declare_subscriber", "query", "declare_liveliness_subscriber", "liveliness_query"],
     "flows": ["ingress"], "permission": "allow", "key_exprs": tf}],
  "subjects": [{"id": "local", "interfaces": ["lo"]}, {"id": "wifi", "interfaces": [wifi]}],
  "policies": [{"rules": ["local_all"], "subjects": ["local"]},
               {"rules": ["graph", "graph_query", "rmf", "tf_up", "tf_interest"], "subjects": ["wifi"]}]}
print(";access_control=" + json.dumps(acl, separators=(",", ":")))
PY
}

start() {
  stop || exit 1
  env_setup
  mkdir -p "$LOGDIR"; rm -f "$LOGDIR"/*.log

  local acl="" qos; qos=$(wifi_qos)
  if [ "$ZSELECT" = 1 ]; then
    acl=$(select_acl) && [[ "$acl" == ";access_control="* ]] || { echo "[$NS] RESULT: FAIL zenoh select: $acl"; exit 1; }
    echo "[$NS] zenoh select: only RMF topics cross Wi-Fi ($(echo $ZSEL_KEYS | wc -w) entries + own TF up)"
  fi
  echo "[$NS] 1/4 router -> $LAPTOP  (link block cap 1 s${qos:+, Wi-Fi data droppable})"
  ZENOH_CONFIG_OVERRIDE="listen/endpoints=[\"tcp/0.0.0.0:7447\"];connect/endpoints=[\"$LAPTOP\"];transport/link/tx/queue/congestion_control/block/wait_before_close=1000000$qos$acl" \
  RUST_LOG=info,zenoh::net::routing::dispatcher::pubsub=off \
    setsid nohup ros2 run rmw_zenoh_cpp rmw_zenohd </dev/null >"$LOGDIR/router.log" 2>&1 &
  wait_for "$LOGDIR/router.log" 'Started Zenoh router' 20 || { echo "[$NS] RESULT: FAIL router did not start"; tail -3 "$LOGDIR/router.log"; exit 1; }

  echo "[$NS] 2/4 bringup ($BRINGUP_PKG $BRINGUP_LAUNCH)"
  setsid nohup ros2 launch "$BRINGUP_PKG" "$BRINGUP_LAUNCH" </dev/null >"$LOGDIR/hw.log" 2>&1 &
  sleep 15
  if grep -qE 'Error setting up zenoh session|Error opening session|process has died' "$LOGDIR/hw.log"; then
    echo "[$NS] RESULT: FAIL bringup"; grep -E 'Error|died' "$LOGDIR/hw.log" | head -3; exit 1; fi

  echo "[$NS] 3/4 navigation ($NAV_PKG $NAV_LAUNCH)"
  setsid nohup ros2 launch "$NAV_PKG" "$NAV_LAUNCH" </dev/null >"$LOGDIR/nav.log" 2>&1 &
  for i in $(seq 1 120); do
    (( $(active_count) >= NAV_READY )) && break
    grep -qE 'Aborting bringup|process has died' "$LOGDIR/nav.log" 2>/dev/null && break; sleep 1; done
  if (( $(active_count) < NAV_READY )); then
    echo "[$NS] RESULT: FAIL navigation"; grep -E 'Failed to change state|Aborting|process has died' "$LOGDIR/nav.log" | head -3; exit 2; fi
  localize_nomotion

  if [ -n "$WATCHDOG" ]; then
    echo "[$NS] 4/4 RMF watchdog ($WATCHDOG --ns $NS --fleet $FLEET)"
    setsid nohup python3 "$WATCHDOG" --ns "$NS" --fleet "$FLEET" </dev/null >"$LOGDIR/watchdog.log" 2>&1 &
    sleep 3
    pgrep -f "rmf_watchdog.py --ns $NS" >/dev/null || { echo "[$NS] RESULT: FAIL watchdog died"; tail -3 "$LOGDIR/watchdog.log"; exit 3; }
  else
    echo "[$NS] 4/4 watchdog skipped"
  fi

  # Optional payload mechanism (limo2 jack). Its failure does NOT fail the robot: navigation
  # and patrols still work; the fleet adapter just will not bid for deliveries (jack_state).
  if [ -n "$PAYLOAD_SERVER" ]; then
    echo "[$NS] +  payload server ($PAYLOAD_SERVER --ns $NS)"
    setsid nohup python3 "$PAYLOAD_SERVER" --ns "$NS" </dev/null >"$LOGDIR/payload.log" 2>&1 &
    if wait_for "$LOGDIR/payload.log" "jack server up" 12; then
      grep -m1 "jack server up" "$LOGDIR/payload.log" | sed "s/^.*jack server up/[$NS]    jack server up/"
    else
      echo "[$NS]    WARNING: payload server not up (no deliveries) - see $LOGDIR/payload.log"; tail -3 "$LOGDIR/payload.log"
    fi
  fi
  echo "[$NS] RESULT: OK"
}

status() {
  echo "[$NS] processes: $(pids | wc -l)"
  (( $(active_count) >= NAV_READY )) && echo "[$NS] nav: ACTIVE" || echo "[$NS] nav: not active"
  grep -hsE 'CRITICAL FAILURE|Aborting|process has died' "$LOGDIR/nav.log" | tail -2
  local n; n=$(grep -cs "Closing transport" "$LOGDIR/router.log")
  echo "[$NS] router transport closes: ${n:-0}"
  pgrep -f "rmf_watchdog.py --ns $NS" >/dev/null && echo "[$NS] watchdog: running" || echo "[$NS] watchdog: not running"
  if [ -n "$PAYLOAD_SERVER" ]; then
    pgrep -f "jack_server.py --ns $NS" >/dev/null && echo "[$NS] payload server: running" || echo "[$NS] payload server: not running"
  fi
}

case "$1" in start) start ;; stop) stop ;; status) status ;; *) echo "usage: $0 start|stop|status"; exit 1 ;; esac
