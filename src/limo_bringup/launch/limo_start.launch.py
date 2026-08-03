# limo_start.launch.py — Humble container version (TG30 lidar via TG.yaml)
import os
import launch
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    port_name = DeclareLaunchArgument(name='port_name', default_value='ttyTHS0')
    odom_topic_name = DeclareLaunchArgument(name='odom_topic_name', default_value='odom')
    open_rviz = DeclareLaunchArgument(name='open_rviz', default_value='false')

    ydlidar_ros_dir = get_package_share_directory('ydlidar_ros2_driver')
    limo_base_dir = get_package_share_directory('limo_base')

    # Chassis driver
    limo_base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(limo_base_dir, 'launch', 'limo_base.launch.py')),
        launch_arguments={
            'port_name': LaunchConfiguration('port_name'),
            'odom_topic_name': LaunchConfiguration('odom_topic_name'),
        }.items()
    )

    # TG30 lidar — explicit TG.yaml (the working config: /dev/ttyUSB1, 512000, TG30)
    ydlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ydlidar_ros_dir, 'launch', 'ydlidar_launch.py')) # ,
      #  launch_arguments={
       #     'params_file': os.path.join(ydlidar_ros_dir, 'params', 'TG.yaml'),
       # }.items()
    )

    # Static TFs (match your Foxy layout; laser target = laser_frame to match TG.yaml frame_id)
    base_link_to_laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_laser',
        arguments=['--x', '0.18', '--y', '0.0', '--z', '0.0',
                   '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_frame']
    )

    base_link_to_camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_camera',
        arguments=['--x', '0.18', '--y', '0.0', '--z', '0.18',
                   '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                   '--frame-id', 'base_link', '--child-frame-id', 'camera_link']
    )

    base_link_to_imu_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_imu',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0',
                   '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link']
    )

    rviz_node = Node(
        package='rviz2',
        name='rviz2',
        executable='rviz2',
        condition=launch.conditions.IfCondition(LaunchConfiguration('open_rviz'))
    )

    return LaunchDescription([
        port_name,
        odom_topic_name,
        open_rviz,
        limo_base_launch,
        ydlidar_launch,
        base_link_to_laser_tf,
        base_link_to_camera_tf,
        base_link_to_imu_tf,
        rviz_node,
    ])


if __name__ == '__main__':
    generate_launch_description()
