import os
import launch
import launch_ros

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='false',
    #                                          description='Use simulation clock if true')

    port_name_arg = DeclareLaunchArgument('port_name', default_value='ttyTHS0',
                                         description='usb bus name, e.g. ttyTHS1')
    odom_frame_arg = DeclareLaunchArgument('odom_frame', default_value='odom',
                                           description='Odometry frame id')
    base_link_frame_arg = DeclareLaunchArgument('base_frame', default_value='base_link',
                                                description='Base link frame id')
    odom_topic_arg = DeclareLaunchArgument('odom_topic_name', default_value='odom',
                                           description='Odometry topic name')
    odom_tf_arg = DeclareLaunchArgument('pub_odom_tf', default_value='True',
                                           description='Odometry topic name')

    # is_scout_mini_arg = DeclareLaunchArgument('is_scout_mini', default_value='false',
    #                                       description='Scout mini model')
    # is_omni_wheel_arg = DeclareLaunchArgument('is_omni_wheel', default_value='false',
    #                                       description='Scout mini omni-wheel model')

    # simulated_robot_arg = DeclareLaunchArgument('simulated_robot', default_value='false',
    #                                                description='Whether running with simulator')
    sim_control_rate_arg = DeclareLaunchArgument('control_rate', default_value='50',
                                                 description='Simulation control loop update rate')
    
    limo_base_node = launch_ros.actions.Node(
        package='limo_base',
        executable='limo_base',  #foxy executable='limo_base',
        output='screen',
        emulate_tty=True,
        parameters=[{
                # 'use_sim_time': launch.substitutions.LaunchConfiguration('use_sim_time'),
                 'port_name': launch.substitutions.LaunchConfiguration('port_name'),                
#                'odom_frame': launch.substitutions.LaunchConfiguration('odom_frame'),
                 'odom_frame': 'limo1_odom',
                 'base_frame': 'limo1_base_footprint',
 #               'base_frame': launch.substitutions.LaunchConfiguration('base_frame'),
                 'odom_topic_name': launch.substitutions.LaunchConfiguration('odom_topic_name'),
                 # Honour the pub_odom_tf launch argument instead of hardcoding True.
                 # limo_start.launch.py passes False so the EKF is the sole publisher
                 # of odom -> base_footprint. value_type=bool converts the substitution
                 # string ('False'/'True') into a real bool for the driver's bool param.
                 'pub_odom_tf': ParameterValue(
                     launch.substitutions.LaunchConfiguration('pub_odom_tf'),
                     value_type=bool),
                 'control_rate': launch.substitutions.LaunchConfiguration('control_rate'),
        }],
        namespace='limo1',
     remappings=[
         ('/odom', '/limo1/odom'),
         ('/imu', '/limo1/imu'),
         ('/cmd_vel', '/limo1/cmd_vel_smoothed'),
         ('/limo1_status', '/limo1/status')
     ]  


  )

    return LaunchDescription([
        # use_sim_time_arg,
        port_name_arg,        
        odom_frame_arg,
        base_link_frame_arg,
        odom_topic_arg,
        odom_tf_arg,
        # is_scout_mini_arg,
        # is_omni_wheel_arg,
        # simulated_robot_arg,
        sim_control_rate_arg,
        limo_base_node
    ])
