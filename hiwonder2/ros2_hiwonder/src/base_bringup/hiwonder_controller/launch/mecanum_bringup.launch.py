#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchService
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from nav2_common.launch import ReplaceString


def launch_setup(context):
    # Enforce Mecanum configuration in Python environment
    os.environ["MACHINE_TYPE"] = "MentorPi_Mecanum"
    os.environ["LIDAR_TYPE"] = "LD19"
    os.environ["need_compile"] = "True"

    namespace_str = LaunchConfiguration("namespace", default="hiwonder2").perform(context).strip("/")
    use_namespace = "false" if namespace_str in ["", "/"] else "true"
    ns = "" if use_namespace == "false" else namespace_str
    frame_prefix = "" if use_namespace == "false" else namespace_str + "_"

    use_sim_time = LaunchConfiguration("use_sim_time", default="false")
    enable_odom = LaunchConfiguration("enable_odom", default="true")
    enable_lidar = LaunchConfiguration("enable_lidar", default="true")
    lidar_delay_val = float(LaunchConfiguration("lidar_delay", default="4.0").perform(context))

    odom_frame = f"{frame_prefix}odom"
    base_frame = f"{frame_prefix}base_footprint"
    imu_frame = f"{frame_prefix}imu_link"

    controller_pkg_dir = get_package_share_directory("hiwonder_controller")
    description_pkg_dir = get_package_share_directory("hiwonder_description")
    driver_pkg_dir = get_package_share_directory("hiwonder_driver")
    ldlidar_pkg_dir = get_package_share_directory("ldlidar_stl_ros2")

    # 1. Robot description (URDF with Mecanum chassis model)
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_pkg_dir, "launch", "robot_description.launch.py")
        ),
        launch_arguments={
            "frame_prefix": frame_prefix,
            "use_gui": "false",
            "use_rviz": "false",
            "use_sim_time": use_sim_time,
            "use_namespace": use_namespace,
            "namespace": ns,
        }.items(),
    )

    # 2. Hardware driver (STM32 serial board at /dev/rrc)
    robot_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(driver_pkg_dir, "launch", "hiwonder_driver.launch.py")
        ),
        launch_arguments={
            "imu_frame": imu_frame,
        }.items(),
    )

    # 3. Mecanum Odometry publisher (4-wheel kinematics + cmd_vel dead-reckoning)
    odom_publisher_node = Node(
        package="hiwonder_controller",
        executable="odom_publisher",
        name="odom_publisher",
        output="screen",
        parameters=[
            os.path.join(controller_pkg_dir, "config", "calibrate_params.yaml"),
            {
                "base_frame_id": base_frame,
                "odom_frame_id": odom_frame,
                "pub_odom_topic": True,
                "machine_type": "MentorPi_Mecanum",
            },
        ],
    )

    # 4. Extended Kalman Filter (robot_localization fusing odom_raw and IMU)
    if use_namespace == "false":
        ekf_param = ReplaceString(
            source_file=os.path.join(controller_pkg_dir, "config", "ekf.yaml"),
            replacements={"namespace/": ""},
        )
    else:
        ekf_param = ReplaceString(
            source_file=os.path.join(controller_pkg_dir, "config", "ekf.yaml"),
            replacements={"namespace/": frame_prefix},
        )

    ekf_filter_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_param, {"use_sim_time": use_sim_time}],
        remappings=[
            ("tf", "/tf"),
            ("tf_static", "/tf_static"),
            ("odometry/filtered", "odom"),
            ("cmd_vel", "hiwonder_controller/cmd_vel"),
        ],
        condition=IfCondition(enable_odom),
    )

    # Group base nodes under namespace
    base_group = GroupAction([
        PushRosNamespace(ns),
        robot_description_launch,
        robot_driver_launch,
        odom_publisher_node,
        ekf_filter_node,
    ])

    # 5. LD19 2D LiDAR node with startup delay to allow USB serial ports to stabilize
    lidar_launch = TimerAction(
        period=lidar_delay_val,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ldlidar_pkg_dir, "launch", "ld19.launch.py")
                ),
                condition=IfCondition(enable_lidar),
            )
        ],
    )

    return [base_group, lidar_launch]


def generate_launch_description():
    env_machine = SetEnvironmentVariable("MACHINE_TYPE", "MentorPi_Mecanum")
    env_lidar = SetEnvironmentVariable("LIDAR_TYPE", "LD19")
    env_compile = SetEnvironmentVariable("need_compile", "True")

    return LaunchDescription([
        env_machine,
        env_lidar,
        env_compile,
        DeclareLaunchArgument("namespace", default_value="hiwonder2", description="Robot namespace (e.g. hiwonder2)"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="Use simulation clock"),
        DeclareLaunchArgument("enable_odom", default_value="true", description="Enable EKF odometry filter"),
        DeclareLaunchArgument("enable_lidar", default_value="true", description="Enable LD19 LiDAR"),
        DeclareLaunchArgument("lidar_delay", default_value="6.0", description="Delay before launching LiDAR in seconds"),
        OpaqueFunction(function=launch_setup),
    ])


if __name__ == "__main__":
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
