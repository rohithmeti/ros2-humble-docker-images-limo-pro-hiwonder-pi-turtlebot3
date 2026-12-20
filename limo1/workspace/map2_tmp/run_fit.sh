source /opt/ros/humble/setup.bash; source /workspace/install/setup.bash; source /root/ws_rmw_zenoh_0111/install/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0 ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/localhost:7447"];scouting/multicast/enabled=false'
timeout 120 ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node --ros-args -r __node:=tmini_probe -r __ns:=/limo1 -r scan:=/limo1/scan_tmini_probe --params-file /workspace/map2_tmp/tmini_probe_230400.yaml > /tmp/tmini_fit.log 2>&1 &
D=$!; sleep 2; ros2 lifecycle set /limo1/tmini_probe configure >/dev/null 2>&1; ros2 lifecycle set /limo1/tmini_probe activate >/dev/null 2>&1
timeout 100 python3 /workspace/map2_tmp/fit_laser2.py 2>&1 | grep -v WARN
kill -INT $D 2>/dev/null; wait
