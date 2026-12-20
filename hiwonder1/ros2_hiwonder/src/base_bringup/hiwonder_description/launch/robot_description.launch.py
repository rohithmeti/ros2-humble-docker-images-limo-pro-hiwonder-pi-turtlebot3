import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    urdf_path = os.path.join(
        get_package_share_directory('hiwonder_description'),
        'urdf',
        'mentorpi.xacro')

    # frame_prefix comes from the caller (controller.launch.py derives it from the
    # namespace). It used to be selected by MACHINE_TYPE, which conflated chassis
    # kinematics with robot identity -- the 'MentorPi_Ackermann' branch returned
    # 'hiwonder2_', meaning "Ackermann chassis", NOT "robot 2" -- and it silently
    # discarded the frame_prefix passed in from odom_publisher.launch.py.
    frame_prefix = LaunchConfiguration('frame_prefix', default='hiwonder1_')
        
    compiled = 'True'
    if compiled == 'True':
        import xacro
        doc = xacro.process_file(urdf_path)
        robot_description = doc.toxml()
    else:
        with open(urdf_path, 'r') as infp:
            robot_description = infp.read()
            
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'rate': 20.0}]
    )
    
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'frame_prefix': frame_prefix, 'use_sim_time': use_sim_time}],
        arguments=[urdf_path],
        remappings=[('tf', '/tf'), ('tf_static', '/tf_static')]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'frame_prefix',
            default_value='hiwonder1_',
            description='TF frame prefix; normally derived from the namespace'),
        joint_state_publisher_node,
        robot_state_publisher_node,
    ])
