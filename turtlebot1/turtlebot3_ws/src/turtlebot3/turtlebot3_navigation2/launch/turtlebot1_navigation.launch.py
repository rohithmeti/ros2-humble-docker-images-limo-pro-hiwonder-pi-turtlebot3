# turtlebot1_navigation.launch.py - Nav2 for the fleet robot "turtlebot1" (2026-10-02).
#
# Same layout as the other fleet robots: every node under /turtlebot1, frames turtlebot1_*,
# the GLOBAL /tf tree (no '/tf' -> 'tf' remap, unlike nav2_bringup's namespaced mode),
# keepout filter, and two lifecycle managers (localization + navigation) - so the fleet
# launcher waits for "Managed nodes are active" twice (NAV_READY=2).
# Run with:  ros2 launch turtlebot3_navigation2 turtlebot1_navigation.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

NS = 'turtlebot1'


def generate_launch_description():
    pkg = get_package_share_directory('turtlebot3_navigation2')
    # The params file uses bare node names (amcl:, controller_server:, ...). A bare key only
    # matches a node in the ROOT namespace, so nest everything under /turtlebot1 (same as
    # nav2_bringup does with root_key) - otherwise every node silently runs on defaults.
    params = RewrittenYaml(source_file=LaunchConfiguration('params_file'), root_key=NS,
                           param_rewrites={}, convert_types=True)
    map_yaml = LaunchConfiguration('map')
    keepout = LaunchConfiguration('keepout_mask')

    def n(package, executable, name, extra=None, remap=None):
        return Node(package=package, executable=executable, name=name, namespace=NS,
                    output='screen', parameters=[params] + (extra or []),
                    remappings=remap or [])

    loc_nodes = ['map_server', 'amcl', 'filter_mask_server', 'costmap_filter_info_server']
    nav_nodes = ['controller_server', 'planner_server', 'behavior_server',
                 'bt_navigator', 'waypoint_follower', 'velocity_smoother']

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'param', 'humble', f'{NS}.yaml')),
        DeclareLaunchArgument('map',
                              default_value=os.path.join(pkg, 'map', 'caarlab_hall_edited.yaml')),
        DeclareLaunchArgument('keepout_mask',
                              default_value=os.path.join(pkg, 'map', 'caarlab_hall_keepout.yaml')),

        # --- localization ---
        n('nav2_map_server', 'map_server', 'map_server', [{'yaml_filename': map_yaml}]),
        n('nav2_amcl', 'amcl', 'amcl'),
        n('nav2_map_server', 'map_server', 'filter_mask_server', [{'yaml_filename': keepout}]),
        n('nav2_map_server', 'costmap_filter_info_server', 'costmap_filter_info_server'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', namespace=NS, output='screen',
             parameters=[{'autostart': True, 'node_names': loc_nodes, 'bond_timeout': 10.0}]),

        # --- navigation ---
        # controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel (2026-10-03: smooth accel/decel)
        n('nav2_controller', 'controller_server', 'controller_server',
          remap=[('cmd_vel', 'cmd_vel_nav')]),
        n('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
          remap=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
        n('nav2_planner', 'planner_server', 'planner_server'),
        n('nav2_behaviors', 'behavior_server', 'behavior_server'),
        n('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        n('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', namespace=NS, output='screen',
             parameters=[{'autostart': True, 'node_names': nav_nodes, 'bond_timeout': 10.0}]),
    ])
