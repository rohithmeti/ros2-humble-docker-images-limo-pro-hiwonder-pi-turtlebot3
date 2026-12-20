import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    namespace = LaunchConfiguration('namespace', default='limo1')
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='limo1',
            description='Namespace of the robot (e.g. limo1)'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true'
        ),

        # Static TF Bridge to connect robot URDF (limo1_camera_link) to camera driver (camera_link)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_link_bridge',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                       '--frame-id', [namespace, '_camera_link'], '--child-frame-id', 'camera_link']
        ),

        # RTAB-Map SLAM Node
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'frame_id': [namespace, '_base_link'],
                'odom_frame_id': [namespace, '_odom'],
                'map_frame_id': 'map',
                'subscribe_depth': True,
                'subscribe_scan': True,
                'approx_sync': True,
                'approx_sync_max_interval': 1.0,
                'queue_size': 100,
                'qos_scan': 2, # Match laser scan QoS
                'qos_image': 2, # Match camera QoS
                'qos_imu': 2,
                # Output 2D map for navigation
                'Grid/FromDepth': 'false', # Generate 2D map from Lidar instead of Depth Camera to avoid noise
                'Reg/Strategy': '1',       # '0'=Visual, '1'=Icp, '2'=Visual+Icp
                'Reg/Force3DoF': 'true'    # 2D SLAM mode
            }],
            remappings=[
                ('rgb/image', '/camera/color/image_raw'),
                ('depth/image', '/camera/depth/image_raw'),
                ('rgb/camera_info', '/camera/color/camera_info'),
                ('scan', ['/', namespace, '/scan']),
                ('odom', ['/', namespace, '/odom']),
                ('grid_map', '/map'),
                ('/tf', '/tf'),
                ('/tf_static', '/tf_static')
            ],
            arguments=['-d'] # Delete previous database to start clean
        )
    ])
