set -e
cd /workspace/map2_tmp
cp -p limo1_navigation_map2.launch.py limo1_navigation_map2.launch.py.bak_pre_lidar2
cp -p navigation2_map2.yaml navigation2_map2.yaml.bak_pre_lidar2
sed -e 's|frame_id: limo1_laser2_frame|frame_id: limo1_laser2_frame|' -e 's|auto_reconnect: false|auto_reconnect: true|' -e 's|range_min: 0.03|range_min: 0.25   # < 0.25 m = limo1 own body (TG30 mount), measured 2026-12-13|' tmini_probe_230400.yaml > tmini_scan2.yaml
sed -i '1i # limo1 small built-in lidar (stock T-mini type, /dev/ydlidar = USB 1-2.4): 230400 baud, ~6 Hz, verified 2026-12-13' tmini_scan2.yaml
python3 - <<'PY'
p='limo1_navigation_map2.launch.py'; s=open(p).read()
a="""    ld = LaunchDescription()"""
assert s.count(a)==1
add='''    # 2026-12-13 TEMP map2: second (small, built-in) lidar -> /limo1/scan2, obstacle source for both costmaps.
    # Mount fitted against the map (87 % of points within 7 cm of a wall): x 0.00, y -0.07, yaw 171 deg in limo1_base_link.
    scan2_driver = Node(
        package="ydlidar_ros2_driver", executable="ydlidar_ros2_driver_node", name="ydlidar_scan2",
        namespace="limo1", output="screen", emulate_tty=True,
        parameters=["/workspace/map2_tmp/tmini_scan2.yaml"],
        remappings=[("scan", "/limo1/scan2")])
    scan2_tf = Node(
        package="tf2_ros", executable="static_transform_publisher", name="limo1_laser2_tf",
        arguments=["--x", "0.0", "--y", "-0.07", "--z", "0.10", "--yaw", "2.9845", "--pitch", "0", "--roll", "0",
                   "--frame-id", "limo1_base_link", "--child-frame-id", "limo1_laser2_frame"])

'''
s=s.replace(a,add+a)
b="""    ld.add_action(nav_group)"""
assert s.count(b)==1
s=s.replace(b,b+"\n    ld.add_action(scan2_driver)\n    ld.add_action(scan2_tf)")
open(p,'w').write(s)
p='navigation2_map2.yaml'; L=open(p).read()
old="""        observation_sources: scan
        scan:
          topic: /limo1/scan
          max_obstacle_height: 2.0
          clearing: true
          marking: true
          data_type: LaserScan
          raytrace_max_range: 25.0
          raytrace_min_range: 0.0
          obstacle_max_range: 20.0
          obstacle_min_range: 0.15
"""
assert L.count(old)==2, L.count(old)
new=old.replace("observation_sources: scan\n","observation_sources: scan scan2\n")+"""        scan2:   # TEMP map2 2026-12-13: small built-in lidar (~6 Hz, 12 m)
          topic: /limo1/scan2
          max_obstacle_height: 2.0
          clearing: true
          marking: true
          data_type: LaserScan
          raytrace_max_range: 8.0
          raytrace_min_range: 0.0
          obstacle_max_range: 6.0
          obstacle_min_range: 0.25
"""
L=L.replace(old,new); open(p,'w').write(L)
PY
python3 -c "import yaml;yaml.safe_load(open('navigation2_map2.yaml'));print('yaml OK')"
python3 -m py_compile limo1_navigation_map2.launch.py && echo launch OK
diff navigation2_map2.yaml.bak_pre_lidar2 navigation2_map2.yaml | head -30
