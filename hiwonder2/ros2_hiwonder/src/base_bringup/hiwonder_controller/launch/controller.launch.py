import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node, PushRosNamespace
from launch.conditions import IfCondition
from nav2_common.launch import ReplaceString
from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, GroupAction

def launch_setup(context):
    compiled = os.environ.get("need_compile", "False")
    namespace_str = LaunchConfiguration("namespace", default="").perform(context).strip("/")
    use_namespace = "false" if namespace_str in ["", "/"] else "true"
    ns = "" if use_namespace == "false" else namespace_str
    # frame_prefix is DERIVED from the namespace, never a second hand-maintained
    # string. namespace "hiwonder2" -> topics /hiwonder2/*, frames hiwonder2_*.
    frame_prefix = "" if use_namespace == "false" else namespace_str + "_"

    use_sim_time = LaunchConfiguration("use_sim_time", default="false")
    enable_odom = LaunchConfiguration("enable_odom", default="true")
    map_frame = LaunchConfiguration("map_frame", default="map")
    odom_frame = LaunchConfiguration("odom_frame", default="{}odom".format(frame_prefix))
    base_frame = LaunchConfiguration("base_frame", default="{}base_footprint".format(frame_prefix))
    imu_frame = LaunchConfiguration("imu_frame", default="{}imu_link".format(frame_prefix))

    controller_package_path = get_package_share_directory("hiwonder_controller")

    odom_publisher_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(controller_package_path, "launch/odom_publisher.launch.py")]),
        launch_arguments={
            "namespace": ns,
            "use_namespace": use_namespace,
            "imu_frame": imu_frame,
            "frame_prefix": frame_prefix,
            "base_frame": base_frame,
            "odom_frame": odom_frame
        }.items()
    )

    if use_namespace == "false":
        ekf_param = ReplaceString(source_file=os.path.join(controller_package_path, "config/ekf.yaml"), replacements={"namespace/": ""})
    else:
        ekf_param = ReplaceString(source_file=os.path.join(controller_package_path, "config/ekf.yaml"), replacements={"namespace/": frame_prefix})
    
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
            ("cmd_vel", "hiwonder_controller/cmd_vel")
        ],
        condition=IfCondition(enable_odom),
    )

    return [
        odom_publisher_launch,
        GroupAction(actions=[PushRosNamespace(ns), ekf_filter_node])
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="", description="Namespace"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("enable_odom", default_value="true"),
        OpaqueFunction(function=launch_setup)
    ])
