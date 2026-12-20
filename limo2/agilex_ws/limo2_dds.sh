#!/bin/bash
# limo2_dds.sh start|stop|status  - limo2 STANDALONE on CycloneDDS (no Zenoh, no RMF).
# Created 2026-10-14 for the AprilTag shelf-docking work. robot_zenoh.sh is untouched and
# still the Zenoh/RMF path; never run both at once (start/stop here kill the whole stack).
#
#   DDS_PROFILE=ip         (default) CycloneDDS on wlan0 -> laptop RViz can see limo2
#   DDS_PROFILE=localhost  traffic stays on limo2
#   APRILTAG=1             bringup with use_apriltag:=true (limo2_apriltag.launch.py, TAG_SIZE default 0.039;
#                          also starts pallet_finder from limo2_pallet_docking)
#   JACK=1                 also start the ESP32 jack server
# Logs: ~/agilex_ws/dds_logs/{hw,nav,apriltag,payload}.log

NS=limo2
WS=/home/agilex/agilex_ws
LOGDIR="$WS/dds_logs"
NAV_READY=1
TAG_SIZE="${TAG_SIZE:-0.040}"   # 2026-12-13: new tags 40 mm black square (was 0.039)
MATCH='rmw_zenohd|ros2 launch|component_container|ekf_node|nav2_|amcl|controller_server|planner_server|bt_navigator|behavior_server|waypoint_follower|velocity_smoother|lifecycle_manager|map_server|costmap_filter_info_server|ydlidar_ros2_driver_node|limo_base|robot_state_publisher|joint_state_publisher|rmf_watchdog|jack_server|tag_watch|pallet_finder|shelf_stage|docking_pid|shelf_ops|shelf_undock'

env_setup() {
  source /opt/ros/humble/setup.bash
  source "$WS/install/setup.bash"
  unset ZENOH_CONFIG_OVERRIDE ZENOH_SESSION_CONFIG_URI ZENOH_ROUTER_CONFIG_URI
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0
  case "${DDS_PROFILE:-ip}" in
    localhost) export CYCLONEDDS_URI=file://$WS/cyclonedds_localhost.xml ;;
    *)         export CYCLONEDDS_URI=file://$WS/cyclonedds_ip.xml ;;
  esac
}

pids() { ps -eo pid=,stat=,cmd= | awk '$2 !~ /^Z/' | grep -E "$MATCH" | grep -vE 'grep|limo2_dds.sh|robot_zenoh.sh' | awk '{print $1}'; }

stop() {
  local p; p=$(pids)
  [ -z "$p" ] && { echo "[$NS] stop: nothing running"; return 0; }
  kill -INT $p 2>/dev/null
  for i in $(seq 1 20); do sleep 0.5; [ -z "$(pids)" ] && break; done
  p=$(pids); [ -n "$p" ] && kill -KILL $p 2>/dev/null && sleep 1
  if [ -z "$(pids)" ]; then echo "[$NS] stop: all stopped"; else
    echo "[$NS] stop: SURVIVORS"; ps -eo pid,cmd | grep -E "$MATCH" | grep -v grep; return 1; fi
}

active_count() { local n; n=$(grep -cs 'Managed nodes are active' "$LOGDIR/nav.log"); echo "${n:-0}"; }
wait_for() { for i in $(seq 1 "$3"); do grep -qE "$2" "$1" 2>/dev/null && return 0; sleep 1; done; return 1; }

start() {
  stop || exit 1
  env_setup
  mkdir -p "$LOGDIR"; rm -f "$LOGDIR"/*.log
  echo "[$NS] DDS: $RMW_IMPLEMENTATION  $CYCLONEDDS_URI  domain $ROS_DOMAIN_ID"

  local tag_args=""
  [ "${APRILTAG:-0}" = 1 ] && tag_args="use_apriltag:=true tag_size:=$TAG_SIZE"
  echo "[$NS] 1/2 bringup (limo_bringup limo_start.launch.py $tag_args)"
  setsid nohup ros2 launch limo_bringup limo_start.launch.py $tag_args </dev/null >"$LOGDIR/hw.log" 2>&1 &
  sleep 15
  # the AprilTag container (GXF) takes 10-20 s; give it up to 25 s more to load the apriltag component
  [ -n "$tag_args" ] && { wait_for "$LOGDIR/hw.log" "Loaded node '/$NS/camera/apriltag'" 25 \
      || echo "[$NS]    WARNING: AprilTag node not confirmed started - see $LOGDIR/hw.log"; }
  if grep -qE 'process has died' "$LOGDIR/hw.log"; then
    echo "[$NS] RESULT: FAIL bringup"; grep -E 'Error|died' "$LOGDIR/hw.log" | head -3; exit 1; fi

  echo "[$NS] 2/2 navigation (limo_bringup limo2_navigation.launch.py)"
  setsid nohup ros2 launch limo_bringup limo2_navigation.launch.py </dev/null >"$LOGDIR/nav.log" 2>&1 &
  for i in $(seq 1 120); do
    (( $(active_count) >= NAV_READY )) && break
    grep -qE 'Aborting bringup|process has died' "$LOGDIR/nav.log" 2>/dev/null && break; sleep 1; done
  if (( $(active_count) < NAV_READY )); then
    echo "[$NS] RESULT: FAIL navigation"; grep -E 'Failed to change state|Aborting|process has died' "$LOGDIR/nav.log" | head -3; exit 2; fi

  if [ "${JACK:-0}" = 1 ]; then
    echo "[$NS] +  jack server"
    setsid nohup python3 /home/agilex/esp32_jack/jack_server.py --ns "$NS" </dev/null >"$LOGDIR/payload.log" 2>&1 &
    wait_for "$LOGDIR/payload.log" "jack server up" 12 || { echo "[$NS]    WARNING: jack server not up"; tail -3 "$LOGDIR/payload.log"; }
  fi
  echo "[$NS] RESULT: OK"
}

status() {
  echo "[$NS] processes: $(pids | wc -l)"
  (( $(active_count) >= NAV_READY )) && echo "[$NS] nav: ACTIVE" || echo "[$NS] nav: not active"
  grep -hsE 'CRITICAL FAILURE|Aborting|process has died' "$LOGDIR/hw.log" "$LOGDIR/nav.log" | tail -3
}

case "$1" in start) start ;; stop) stop ;; status) status ;; *) echo "usage: $0 start|stop|status"; exit 1 ;; esac
