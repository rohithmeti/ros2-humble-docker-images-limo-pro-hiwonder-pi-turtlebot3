#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
  # LDROBOT LiDAR publisher node
  ldlidar_node = Node(
      package="ldlidar_stl_ros2",
      executable="ldlidar_stl_ros2_node",
      name="LD19",
      # Namespaced so two hiwonders do not both register a node at /LD19.
      # Params below use ABSOLUTE topic/frame names, so this changes only the node name.
      namespace="hiwonder2",
      output="screen",
      parameters=[
        {"product_name": "LDLiDAR_LD19"},
        {"topic_name": "/hiwonder2/scan"},
        {"frame_id": "hiwonder2_lidar_frame"},
        {"port_name": "/dev/ttyUSB0"},
        {"port_baudrate": 230400},
        {"laser_scan_dir": True},
        {"enable_angle_crop_func": False},
        {"angle_crop_min": 135.0},
        {"angle_crop_max": 225.0}
      ]
  )

  ld = LaunchDescription()
  ld.add_action(ldlidar_node)
  return ld
