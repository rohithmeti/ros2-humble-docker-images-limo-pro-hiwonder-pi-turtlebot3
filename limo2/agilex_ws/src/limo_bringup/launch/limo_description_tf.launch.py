#!/usr/bin/env python3
"""
limo_description_tf.launch.py
=============================
Publishes the COMPLETE robot TF tree straight from the URDF
(limo_description/urdf/limo_four_diff.xacro). Nothing is hand-injected.

This REPLACES the ad-hoc static_transform_publisher nodes that were scattered
across limo_start.launch.py, ydlidar_launch.py and limo_base/open_ydlidar_launch.py.

Frames published (all prefixed with "<ns>_"):

    <ns>_base_footprint
      └── <ns>_base_link                      (0, 0, 0.15)
           ├── <ns>_inertial_link             (0, 0, 0)
           ├── <ns>_laser_link                (0.103, 0, -0.034)
           ├── <ns>_depth_camera_link         (0.084, 0, 0.30)
           │     └── <ns>_depth_link
           ├── <ns>_imu_link                  (0, 0, -0.10)
           ├── <ns>_front_left_wheel_link     ( 0.10,  0.065, -0.10)
           ├── <ns>_front_right_wheel_link    ( 0.10, -0.065, -0.10)
           ├── <ns>_rear_left_wheel_link      (-0.10,  0.065, -0.10)
           └── <ns>_rear_right_wheel_link     (-0.10, -0.065, -0.10)

IMPORTANT — what this file deliberately does NOT publish:
  <ns>_odom -> <ns>_base_footprint
  That transform must come from EXACTLY ONE source. The EKF (robot_localization,
  publish_tf: true) owns it. Therefore limo_base MUST be launched with
  pub_odom_tf:=False, otherwise both fight over the same parent->child pair.

  map -> <ns>_odom is owned by AMCL. Do not publish it here either.
"""

import os
import xacro

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _build_prefixed_urdf(xacro_path, prefix):
    """Process the xacro and prefix every link name / link reference with `prefix`."""
    doc = xacro.process_file(xacro_path)
    urdf = doc.toprettyxml(indent='  ')
    # '<link name="foo">'                  -> '<link name="ns_foo">'
    urdf = urdf.replace('link name="', 'link name="{}'.format(prefix))
    # '<parent link="foo"/>' / '<child link="foo"/>' -> prefixed
    # (safe: 'link name="' does not contain the substring 'link="')
    urdf = urdf.replace('link="', 'link="{}'.format(prefix))
    return urdf


def _setup(context, *args, **kwargs):
    namespace = LaunchConfiguration('namespace').perform(context)
    model = LaunchConfiguration('model').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    pub_joint_states = LaunchConfiguration('publish_joint_states').perform(context).lower() == 'true'

    prefix = '{}_'.format(namespace) if namespace else ''

    xacro_path = os.path.join(
        get_package_share_directory('limo_description'), 'urdf', model)
    if not os.path.exists(xacro_path):
        raise RuntimeError('URDF not found: {}'.format(xacro_path))

    robot_desc = _build_prefixed_urdf(xacro_path, prefix)

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            namespace=namespace,
            output='screen',
            parameters=[{
                'robot_description': robot_desc,
                'use_sim_time': use_sim_time,
                # frame_prefix is left empty: the prefix is already baked into
                # the URDF above, so applying it twice would double-prefix.
                'frame_prefix': '',
            }],
        )
    ]

    # The four wheel joints are 'continuous'. robot_state_publisher only emits
    # their transforms when it receives /joint_states. Without this the wheel
    # frames simply never appear in TF (cosmetic in RViz; no effect on nav).
    if pub_joint_states:
        nodes.append(
            Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                name='joint_state_publisher',
                namespace=namespace,
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='limo2',
            description='Robot namespace; also used as the TF frame prefix (<ns>_base_link ...)'),
        DeclareLaunchArgument(
            'model', default_value='limo_four_diff.xacro',
            description='URDF/xacro file inside limo_description/urdf/'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation clock'),
        DeclareLaunchArgument(
            'publish_joint_states', default_value='true',
            description='Run joint_state_publisher so the wheel frames appear in TF'),
        OpaqueFunction(function=_setup),
    ])
