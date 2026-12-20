#!/bin/bash
# inside limo1 container: try the small lidar on /dev/ydlidar with T-mini settings at a given baud, 10 s, test topic only
B=$1; P=/workspace/map2_tmp/tmini_probe_$B.yaml
cat > $P <<Y
/**:
  ros__parameters:
    port: /dev/ydlidar
    frame_id: limo1_laser2_frame
    ignore_array: ""
    baudrate: $B
    lidar_type: 1
    device_type: 0
    sample_rate: 4
    abnormal_check_count: 4
    fixed_resolution: true
    reversion: true
    inverted: true
    auto_reconnect: false
    isSingleChannel: true
    intensity: false
    support_motor_dtr: false
    angle_max: 180.0
    angle_min: -180.0
    range_max: 12.0
    range_min: 0.03
    frequency: 10.0
    invalid_range_is_inf: false
Y
source /opt/ros/humble/setup.bash; source /workspace/install/setup.bash; source /root/ws_rmw_zenoh_0111/install/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0 ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/localhost:7447"];scouting/multicast/enabled=false'
timeout 14 ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node --ros-args -r __node:=tmini_probe -r __ns:=/limo1 -r scan:=/limo1/scan_tmini_probe --params-file $P > /tmp/tmini_$B.log 2>&1 &
sleep 2; ros2 lifecycle set /limo1/tmini_probe configure >/dev/null 2>&1; ros2 lifecycle set /limo1/tmini_probe activate >/dev/null 2>&1
timeout 9 ros2 topic hz /limo1/scan_tmini_probe 2>/dev/null | grep -m2 "average rate" ; wait
echo "--- driver log ($B):"; grep -iE "lidar|model|baud|fail|error|scan freq|sample|version|health|SN" /tmp/tmini_$B.log | head -12
