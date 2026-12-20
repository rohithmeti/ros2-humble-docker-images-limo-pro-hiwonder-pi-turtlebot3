from launch_ros.actions import Node
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    imu_frame = LaunchConfiguration('imu_frame', default='imu_link')
    imu_frame_arg = DeclareLaunchArgument('imu_frame', default_value=imu_frame)

    hiwonder_driver_node = Node(
        package='hiwonder_driver',
        executable='hiwonder_driver',
        output='screen',
        parameters=[{'imu_frame': imu_frame}]
    )

    return LaunchDescription([
        imu_frame_arg,
        hiwonder_driver_node
    ])

if __name__ == '__main__':
    # 创建一个LaunchDescription对象(create a LaunchDescription object)
    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
