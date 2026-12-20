#!/bin/bash
# robot_vda.sh start|stop|status|restart-vda|bringup|nav|watchdog|payload|shelf|vda|stop-own
#   (runs ON the robot; deployed by Fleet_VDA.sh from the laptop)
#   restart-vda = only the VDA 5050 node (after a code deploy) - bringup, Nav2/AMCL and watchdog keep running
#   bringup|nav|watchdog|payload|vda|buzzer = one step on its own; stop-own = stop only what these steps started
#   (use those two on a robot someone else is working on: `stop` kills every ROS / jack process on it)
#
# VDA 5050 layout (2026-10-14): the robot's ROS stays on the robot - CycloneDDS restricted to 127.0.0.1
# (cyclonedds_localhost.xml, domain 0, no Zenoh router). The ONLY link to the laptop is the VDA 5050 robot
# node (fleet_vda5050_robot) talking MQTT to the broker on the laptop.
# Same steps / same robot launch files as robot_zenoh.sh (which stays as the Zenoh fallback):
#   1/4 bringup -> 2/4 Nav2 -> 3/4 RMF watchdog (+ payload server on limo2) -> 4/4 VDA 5050 robot node
# Nothing in the robot's ROS / Nav2 configuration is changed: the middleware is chosen by environment only.
# Config comes from env vars set by Fleet_VDA.sh.

NS="${ROBOT_NS:-limo1}"
WS="${WS_DIR:-/workspace}"
VWS="${VDA_WS:-/root/vda5050_ws}"
BRINGUP_PKG="${BRINGUP_PKG:-limo_bringup}"
BRINGUP_LAUNCH="${BRINGUP_LAUNCH:-limo_start.launch.py}"
NAV_PKG="${NAV_PKG:-limo_bringup}"
NAV_LAUNCH="${NAV_LAUNCH:-${NS}_navigation.launch.py}"
WATCHDOG="${WATCHDOG:-}"
PAYLOAD_SERVER="${PAYLOAD_SERVER:-}"
BRINGUP_ARGS="${BRINGUP_ARGS:-}"      # extra bringup launch args (limo2: use_apriltag:=true tag_size:=0.040)
SHELF_OPS="${SHELF_OPS:-0}"           # 1 = start shelf_ops (limo2_pallet_docking): /<ns>/shelf_pick|shelf_drop|shelf_stop
FLEET="${FLEET_NAME:-limo1_fleet}"
NAV_READY="${NAV_READY:-1}"
EXTRA_ENV="${EXTRA_ENV:-}"
LOGDIR="$WS/vda_logs"
# every process of a robot stack (Zenoh or VDA mode) - so a switch from one mode to the other leaves nothing behind
MATCH='rmw_zenohd|ros2 launch|component_container|ekf_node|nav2_|amcl|controller_server|planner_server|bt_navigator|behavior_server|waypoint_follower|velocity_smoother|lifecycle_manager|map_server|costmap_filter_info_server|ydlidar_ros2_driver_node|ldlidar|limo_base|hiwonder_driver|odom_publisher|robot_state_publisher|joint_state_publisher|rmf_watchdog|turtlebot3_ros|ld08_driver|jack_server|fleet_vda5050_robot/robot|fleet_vda5050_robot/obstacle_buzzer|pallet_finder|shelf_ops|shelf_stage|docking_pid|shelf_undock'

env_setup() {
  source /opt/ros/humble/setup.bash
  source "$WS/install/setup.bash"
  source "$VWS/install/setup.bash"
  unset ZENOH_CONFIG_OVERRIDE ZENOH_SESSION_CONFIG_URI ZENOH_ROUTER_CONFIG_URI ROS_LOCALHOST_ONLY
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0
  export CYCLONEDDS_URI="file://$VWS/cyclonedds_localhost.xml"
  [ -n "$EXTRA_ENV" ] && export $EXTRA_ENV
}

pids() { ps -eo pid=,stat=,cmd= | awk '$2 !~ /^Z/' | grep -E "$MATCH" | grep -vE 'grep|robot_vda.sh|robot_zenoh.sh' | awk '{print $1}'; }

stop() {
  local p; p=$(pids)
  [ -z "$p" ] && { echo "[$NS] stop: nothing running"; return 0; }
  kill -INT $p 2>/dev/null           # SIGINT first: drivers (lidar motor) and the VDA node (OFFLINE) shut down cleanly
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

preflight() {
  [ -f "$VWS/cyclonedds_localhost.xml" ] || { echo "[$NS] RESULT: FAIL $VWS/cyclonedds_localhost.xml missing"; exit 1; }
  [ -f "$VWS/install/setup.bash" ] || { echo "[$NS] RESULT: FAIL $VWS not built (fleet_vda5050_robot)"; exit 1; }
  env_setup
  ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1 || { echo "[$NS] RESULT: FAIL rmw_cyclonedds_cpp not installed"; exit 1; }
  mkdir -p "$LOGDIR"
}

# Every step runs in its own process group (setsid) whose id is kept in $LOGDIR/<step>.pgid, so `stop-own` stops
# exactly what this script started - on a shared robot (limo2: someone else's jack / AprilTag work) the pattern-based
# `stop` would also kill other people's ROS and jack processes.
launch() {   # step-name log-file command...
  local name=$1 log=$2; shift 2
  setsid nohup "$@" </dev/null >"$log" 2>&1 &
  echo $! > "$LOGDIR/$name.pgid"
}

step_bringup() {
  echo "[$NS] 1/4 bringup ($BRINGUP_PKG $BRINGUP_LAUNCH $BRINGUP_ARGS)"
  launch bringup "$LOGDIR/hw.log" ros2 launch "$BRINGUP_PKG" "$BRINGUP_LAUNCH" $BRINGUP_ARGS
  sleep 15
  # limo2 AprilTag pipeline (Isaac ROS GXF container) needs 10-20 s more to load (same wait as limo2_dds.sh)
  if [[ "$BRINGUP_ARGS" == *use_apriltag:=true* ]]; then
    if wait_for "$LOGDIR/hw.log" "Loaded node '/$NS/camera/apriltag'" 25; then echo "[$NS]     AprilTag pipeline loaded"
    else echo "[$NS]     WARNING: AprilTag node not loaded yet - shelf_pick will fail until it is (see $LOGDIR/hw.log)"; fi
  fi
  if grep -qE 'process has died' "$LOGDIR/hw.log"; then
    echo "[$NS] RESULT: FAIL bringup"; grep -E 'Error|died' "$LOGDIR/hw.log" | head -3; exit 1; fi
}

step_nav() {
  echo "[$NS] 2/4 navigation ($NAV_PKG $NAV_LAUNCH)"
  launch nav "$LOGDIR/nav.log" ros2 launch "$NAV_PKG" "$NAV_LAUNCH"
  for i in $(seq 1 120); do
    (( $(active_count) >= NAV_READY )) && break
    grep -qE 'Aborting bringup|process has died' "$LOGDIR/nav.log" 2>/dev/null && break; sleep 1; done
  if (( $(active_count) < NAV_READY )); then
    echo "[$NS] RESULT: FAIL navigation"; grep -E 'Failed to change state|Aborting|process has died' "$LOGDIR/nav.log" | head -3; exit 2; fi
  localize_nomotion
}

step_watchdog() {
  if [ -z "$WATCHDOG" ]; then echo "[$NS] 3/4 watchdog skipped"; return; fi
  echo "[$NS] 3/4 RMF watchdog ($WATCHDOG --ns $NS --fleet $FLEET)"
  launch watchdog "$LOGDIR/watchdog.log" python3 -u "$WATCHDOG" --ns "$NS" --fleet "$FLEET"
  sleep 3
  pgrep -f "rmf_watchdog.py --ns $NS" >/dev/null || { echo "[$NS] RESULT: FAIL watchdog died"; tail -3 "$LOGDIR/watchdog.log"; exit 3; }
}

step_payload() {
  [ -z "$PAYLOAD_SERVER" ] && return
  echo "[$NS] +   payload server ($PAYLOAD_SERVER --ns $NS)"
  launch payload "$LOGDIR/payload.log" python3 -u "$PAYLOAD_SERVER" --ns "$NS"
  wait_for "$LOGDIR/payload.log" "jack server up" 12 || echo "[$NS]     WARNING: payload server not up - see $LOGDIR/payload.log"
}

# 2026-12-14 shelf integration: shelf_ops runs the whole shelf pick (AprilTag dock + jack up) / drop (jack down +
# reverse out) behind /<ns>/shelf_pick and /<ns>/shelf_drop; the VDA 5050 pick/drop actions call those (limo2.yaml).
# Not fatal: without it the robot still navigates; a pick/drop then fails (the adapter holds the task).
step_shelf() {
  [ "$SHELF_OPS" = 1 ] || return
  echo "[$NS] +   shelf_ops (limo2_pallet_docking: /$NS/shelf_pick, /$NS/shelf_drop, /$NS/shelf_stop)"
  launch shelf "$LOGDIR/shelf_ops.log" ros2 run limo2_pallet_docking shelf_ops --ros-args -r __ns:=/$NS
  if wait_for "$LOGDIR/shelf_ops.log" "shelf_ops up" 20; then echo "[$NS]     shelf_ops up"
  else echo "[$NS]     WARNING: shelf_ops not up - see $LOGDIR/shelf_ops.log"; tail -2 "$LOGDIR/shelf_ops.log"; fi
}

start() {
  stop || exit 1
  preflight
  rm -f "$LOGDIR"/*.log "$LOGDIR"/*.pgid
  echo "[$NS] middleware: CycloneDDS on 127.0.0.1 only, domain 0"
  step_bringup
  step_nav
  step_watchdog
  step_payload
  step_shelf
  start_vda
  echo "[$NS] RESULT: OK"
}

start_vda() {
  echo "[$NS] 4/4 VDA 5050 robot node (fleet_vda5050_robot, MQTT -> laptop broker)"
  launch vda "$LOGDIR/vda5050.log" ros2 run fleet_vda5050_robot robot --ros-args \
    -p config:="$VWS/src/fleet_vda5050_robot/config/$NS.yaml"
  if wait_for "$LOGDIR/vda5050.log" 'MQTT: connected' 15; then
    echo "[$NS]     MQTT connected to the laptop broker"
  else
    echo "[$NS] RESULT: FAIL VDA 5050 node not connected"; tail -3 "$LOGDIR/vda5050.log"; exit 4; fi
  start_buzzer
}

# Obstacle buzzer (2026-10-28): sounds the robot's buzzer / speaker while it is on a Nav2 goal and blocked.
# Not fatal: a robot without a working sound device still runs (the log says why).
start_buzzer() {
  pkill -INT -f "fleet_vda5050_robot/obstacle_buzzer" 2>/dev/null && sleep 1
  launch buzzer "$LOGDIR/buzzer.log" ros2 run fleet_vda5050_robot obstacle_buzzer --ros-args \
    -p config:="$VWS/src/fleet_vda5050_robot/config/$NS.yaml"
  if wait_for "$LOGDIR/buzzer.log" 'obstacle buzzer up' 15; then
    echo "[$NS]     obstacle buzzer running ($(grep -oE 'backend [a-z]+' "$LOGDIR/buzzer.log" | head -1))"
  else
    echo "[$NS]     WARN obstacle buzzer did not start: $(tail -1 "$LOGDIR/buzzer.log")"; fi
}

stop_own() {   # only the process groups this script started (pgid files), newest step first
  local f g any=0
  for f in buzzer vda shelf payload watchdog nav bringup; do
    [ -f "$LOGDIR/$f.pgid" ] || continue
    g=$(cat "$LOGDIR/$f.pgid")
    if kill -0 -- "-$g" 2>/dev/null; then
      any=1; kill -INT -- "-$g" 2>/dev/null
      for i in $(seq 1 20); do sleep 0.5; kill -0 -- "-$g" 2>/dev/null || break; done
      kill -0 -- "-$g" 2>/dev/null && kill -KILL -- "-$g" 2>/dev/null
      echo "[$NS] stop-own: $f stopped"
    fi
    rm -f "$LOGDIR/$f.pgid"
  done
  [ $any = 0 ] && echo "[$NS] stop-own: nothing of ours running"
}

stop_vda() {   # only the VDA 5050 node (+ its obstacle buzzer): clean stop = OFFLINE + any running Nav2 goal cancelled
  pkill -INT -f "fleet_vda5050_robot/obstacle_buzzer" 2>/dev/null; rm -f "$LOGDIR/buzzer.pgid"
  local p; p=$(pgrep -f "fleet_vda5050_robot/robot")
  if [ -n "$p" ]; then
    kill -INT $p
    for i in $(seq 1 20); do sleep 0.5; pgrep -f "fleet_vda5050_robot/robot" >/dev/null || break; done
    p=$(pgrep -f "fleet_vda5050_robot/robot"); [ -n "$p" ] && kill -KILL $p
  fi
  rm -f "$LOGDIR/vda.pgid"
  echo "[$NS] stop-vda: VDA 5050 node stopped (rest of the stack untouched)"
}

restart_vda() {
  stop_vda
  env_setup
  mv -f "$LOGDIR/vda5050.log" "$LOGDIR/vda5050.prev.log" 2>/dev/null
  start_vda
  echo "[$NS] RESULT: OK (VDA 5050 node restarted, rest of the stack untouched)"
}

status() {
  echo "[$NS] processes: $(pids | wc -l)  (middleware: $(ps -eo cmd | grep -c '[r]mw_zenohd') zenoh routers)"
  (( $(active_count) >= NAV_READY )) && echo "[$NS] nav: ACTIVE" || echo "[$NS] nav: not active"
  grep -hsE 'CRITICAL FAILURE|Aborting|process has died' "$LOGDIR/nav.log" | tail -2
  pgrep -f "rmf_watchdog.py --ns $NS" >/dev/null && echo "[$NS] watchdog: running" || echo "[$NS] watchdog: not running"
  if pgrep -f "fleet_vda5050_robot/robot" >/dev/null; then
    local drops; drops=$(grep -c 'MQTT: connection lost' "$LOGDIR/vda5050.log" 2>/dev/null); echo "[$NS] vda5050 node: running (${drops:-0} MQTT drops)"
  else echo "[$NS] vda5050 node: NOT running"; fi
  pgrep -f "fleet_vda5050_robot/obstacle_buzzer" >/dev/null && echo "[$NS] obstacle buzzer: running" || echo "[$NS] obstacle buzzer: not running"
  if [ "$SHELF_OPS" = 1 ]; then
    pgrep -f "limo2_pallet_docking/shelf_ops" >/dev/null && echo "[$NS] shelf_ops: running" || echo "[$NS] shelf_ops: NOT running"
    pgrep -f "limo2_pallet_docking/pallet_finder" >/dev/null && echo "[$NS] pallet_finder: running" || echo "[$NS] pallet_finder: NOT running"
  fi
}

case "$1" in start) start ;; stop) stop ;; status) status ;; restart-vda) restart_vda ;; stop-vda) stop_vda ;; stop-own) stop_own ;;
  bringup|nav|watchdog|payload|shelf|vda|buzzer)   # one step on its own (shared robot / step-by-step tests); no stop before
    preflight
    if [ "$1" = vda ]; then start_vda; elif [ "$1" = buzzer ]; then start_buzzer; elif [ "$1" = shelf ]; then step_shelf; else "step_$1"; fi
    echo "[$NS] RESULT: OK ($1)" ;;
  *) echo "usage: $0 start|stop|status|restart-vda|stop-vda|bringup|nav|watchdog|payload|shelf|vda|buzzer|stop-own"; exit 1 ;; esac
