# limo_start_ackermann.launch.py — Ackermann version for LIMO 1 (TG30 lidar + limo_ackerman.xacro)
import os
import launch
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    namespace = LaunchConfiguration("namespace", default="limo1")
    declare_namespace = DeclareLaunchArgument(
        name="namespace",
        default_value="limo1",
        description="Top-level namespace of the robot"
    )

    port_name = DeclareLaunchArgument(name="port_name", default_value="ttyTHS0")
    odom_topic_name = DeclareLaunchArgument(name="odom_topic_name", default_value="odom")
    open_rviz = DeclareLaunchArgument(name="open_rviz", default_value="false")
    pub_odom_tf = DeclareLaunchArgument(name="pub_odom_tf", default_value="False")

    ydlidar_ros_dir = get_package_share_directory("ydlidar_ros2_driver")
    limo_base_dir = get_package_share_directory("limo_base")

    # Chassis driver
    limo_base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(limo_base_dir, "launch", "limo_base.launch.py")),
        launch_arguments={
            "port_name": LaunchConfiguration("port_name"),
            "odom_topic_name": LaunchConfiguration("odom_topic_name"),
            "pub_odom_tf": "False",
        }.items()
    )

    # Lidar — explicit TG.yaml (/dev/ttyUSB1, 512000, TG30)
    ydlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ydlidar_ros_dir, "launch", "ydlidar_launch.py"))
    )

    # Robot TF frames via Ackermann URDF (limo_ackerman.xacro)
    limo_bringup_dir = get_package_share_directory("limo_bringup")
    description_tf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(limo_bringup_dir, "launch", "limo_description_tf.launch.py")),
        launch_arguments={
            "namespace": namespace,
            "model": "limo_ackerman.xacro",
        }.items()
    )

    rviz_node = Node(
        package="rviz2",
        name="rviz2",
        executable="rviz2",
        condition=launch.conditions.IfCondition(LaunchConfiguration("open_rviz"))
    )

    return LaunchDescription([
        declare_namespace,
        port_name,
        odom_topic_name,
        open_rviz,
        pub_odom_tf,
        limo_base_launch,
        ydlidar_launch,
        rviz_node,
        description_tf_launch,
    ])


if __name__ == "__main__":
    generate_launch_description()
