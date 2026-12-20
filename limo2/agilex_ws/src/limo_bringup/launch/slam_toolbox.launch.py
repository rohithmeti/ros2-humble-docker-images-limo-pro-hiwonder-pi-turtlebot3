import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

# TF OWNERSHIP DURING A MAPPING RUN (2026-09-13)
# ------------------------------------------------------------------
# slam_toolbox needs <ns>_odom -> <ns>_base_link to scan-match. Nothing in
# limo_start.launch.py publishes it: that launch passes pub_odom_tf:=False
# into limo_base (the EKF is the sole owner of that edge), and the EKF itself
# lives in limo_localization.launch.py, which is only pulled in by
# limo2_navigation.launch.py. So `limo_start + slam_toolbox` left the edge
# with ZERO publishers and slam_toolbox never produced a map.
#
# Running the nav stack alongside is NOT the fix: it starts AMCL + map_server,
# which fight slam_toolbox for map -> <ns>_odom.
#
# Fix: this launch brings up ekf_filter_node itself, with the SAME name,
# namespace and param file the navigation stack uses, so the EKF stays the
# single authoritative publisher of <ns>_odom -> <ns>_base_footprint and
# slam_toolbox scan-matches against filtered (wheel + IMU) odometry.
#
# use_ekf:=false if you are already running the navigation stack, otherwise
# two ekf_filter_node instances would both publish the same TF edge
# (the issue-14 duplicate-publisher fault).


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    namespace = LaunchConfiguration('namespace', default='limo2')
    use_ekf = LaunchConfiguration('use_ekf', default='true')

    limo_bringup_dir = get_package_share_directory('limo_bringup')

    # Default path to the slam toolbox configuration yaml
    slam_config_file = LaunchConfiguration(
        'slam_config_file',
        default=os.path.join(limo_bringup_dir, 'config_files', 'slam_box.yaml')
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='limo2',
            description='Namespace of the robot (e.g. limo2)'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true'
        ),
        DeclareLaunchArgument(
            'slam_config_file',
            default_value=slam_config_file,
            description='Full path to the slam configuration file to load'
        ),
        DeclareLaunchArgument(
            'use_ekf',
            default_value='true',
            description='Start ekf_filter_node here. Set false ONLY if the '
                        'navigation stack (which starts its own EKF) is '
                        'already running, to avoid two publishers of '
                        '<ns>_odom -> <ns>_base_footprint.'
        ),

        # === EKF — sole publisher of <ns>_odom -> <ns>_base_footprint ===
        # Same package/executable/name/params as limo_localization.launch.py,
        # pushed into the robot namespace so the fully-qualified node name
        # matches the navigation stack's (/<ns>/ekf_filter_node). ekf.yaml
        # uses the '/**:' wildcard key, so params load under any namespace,
        # and its odom0 / imu0 topics are absolute.
        GroupAction(
            condition=IfCondition(use_ekf),
            actions=[
                PushRosNamespace(namespace),
                Node(
                    package='robot_localization',
                    executable='ekf_node',
                    name='ekf_filter_node',
                    output='screen',
                    parameters=[
                        os.path.join(limo_bringup_dir, 'param', 'ekf.yaml'),
                        {'use_sim_time': use_sim_time},
                    ],
                    remappings=[('odometry/filtered',
                                 ['/', namespace, '/odometry/filtered'])]
                ),
            ]
        ),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                slam_config_file,
                {
                    'use_sim_time': use_sim_time,
                    'odom_frame': [namespace, '_odom'],
                    'base_frame': [namespace, '_base_link'],
                    'map_frame': 'map',
                    'scan_topic': ['/', namespace, '/scan']
                }
            ],
            remappings=[
                ('/map', '/map'),
                ('/tf', '/tf'),
                ('/tf_static', '/tf_static'),
            ]
        )
    ])
