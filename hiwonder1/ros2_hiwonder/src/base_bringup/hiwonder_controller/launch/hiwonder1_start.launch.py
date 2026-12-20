import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    hiwonder_controller_dir = get_package_share_directory("hiwonder_controller")
    ldlidar_dir = get_package_share_directory("ldlidar_stl_ros2")

    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(hiwonder_controller_dir, "launch", "controller.launch.py")),
        launch_arguments={'namespace': 'hiwonder1'}.items()
    )

    lidar_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(ldlidar_dir, "launch", "ld19.launch.py"))
            )
        ]
    )

    return LaunchDescription([
        base_launch,
        lidar_launch
    ])
