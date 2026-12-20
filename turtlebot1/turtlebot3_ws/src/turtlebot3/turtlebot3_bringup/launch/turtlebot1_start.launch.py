# turtlebot1_start.launch.py - TurtleBot3 burger hardware bringup for the RMF fleet (2026-10-02).
#
# Fleet conventions (same as limo1/limo2/hiwonder1/hiwonder2):
#   topics  -> /turtlebot1/*            (scan, odom, cmd_vel, imu, battery_state, joint_states)
#   frames  -> turtlebot1_<frame>       (turtlebot1_odom, turtlebot1_base_footprint, turtlebot1_base_scan)
#   TF      -> the GLOBAL /tf and /tf_static (one tree for the whole fleet)
# Stock robot.launch.py's own namespace support names frames "turtlebot1/odom" instead,
# so this wrapper passes the prefix explicitly and leaves the drivers' namespace param empty.
# Run with:  ros2 launch turtlebot3_bringup turtlebot1_start.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, TimerAction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

NS = 'turtlebot1'
PREFIX = NS + '_'


def generate_launch_description():
    model = os.environ.get('TURTLEBOT3_MODEL', 'burger')
    bringup = get_package_share_directory('turtlebot3_bringup')
    urdf = os.path.join(get_package_share_directory('turtlebot3_description'),
                        'urdf', f'turtlebot3_{model}.urdf')
    tb3_params = os.path.join(bringup, 'param', 'humble', f'{model}_{NS}.yaml')
    usb_port = LaunchConfiguration('usb_port')

    robot_description = ParameterValue(
        Command(['xacro ', urdf, ' namespace:=', PREFIX]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('usb_port', default_value='/dev/ttyACM0'),
        # namespace is set on every Node (not via PushRosNamespace): a TimerAction runs
        # outside the GroupAction's scope, which left the lidar publishing on plain /scan.
        GroupAction([
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace=NS, output='screen',
                 parameters=[{'robot_description': robot_description, 'use_sim_time': False}]),
            Node(package='turtlebot3_node', executable='turtlebot3_ros',
                 namespace=NS, output='screen', arguments=['-i', usb_port],
                 parameters=[tb3_params, {'namespace': ''}]),
            # LDS-02 needs the USB serial a moment after the OpenCR comes up
            TimerAction(period=2.0, actions=[
                Node(package='ld08_driver', executable='ld08_driver', name='ld08_driver',
                     namespace=NS, output='screen',
                     parameters=[{'frame_id': PREFIX + 'base_scan', 'namespace': ''}]),
            ]),
        ]),
    ])
