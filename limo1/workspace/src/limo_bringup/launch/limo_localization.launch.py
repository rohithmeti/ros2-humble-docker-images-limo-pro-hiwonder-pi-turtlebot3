import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

def generate_launch_description():
    bringup_dir = get_package_share_directory("limo_bringup")

    namespace = LaunchConfiguration("namespace")
    map_yaml_file = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    params_file = LaunchConfiguration("params_file")
    use_lifecycle_mgr = LaunchConfiguration("use_lifecycle_mgr")

    remappings = []
    param_substitutions = {
        "use_sim_time": use_sim_time,
        "yaml_filename": map_yaml_file}

    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key=namespace,
        param_rewrites=param_substitutions,
        convert_types=True)

    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="",
            description="Top-level namespace"),
        DeclareLaunchArgument("map",
            default_value=os.path.join(bringup_dir, "maps", "caarlab_hall.yaml"),
            description="Full path to map yaml file"),
        DeclareLaunchArgument("use_sim_time", default_value="false",
            description="Use simulation clock if true"),
        DeclareLaunchArgument("autostart", default_value="true",
            description="Automatically startup nav2 stack"),
        DeclareLaunchArgument("params_file",
            default_value=os.path.join(bringup_dir, "param", "navigation2.yaml"),
            description="Full path to the ROS2 parameters file"),
        DeclareLaunchArgument("use_lifecycle_mgr", default_value="true",
            description="Whether to launch the lifecycle manager"),

        # === EKF NODE — fuses wheel odom + IMU ===
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[os.path.join(bringup_dir, "param", "ekf.yaml")],
            remappings=[("odometry/filtered", "/limo1/odometry/filtered")]
        ),

        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[configured_params],
            remappings=remappings),

        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            output="screen",
            parameters=[configured_params],
            remappings=remappings),

        Node(
            condition=IfCondition(use_lifecycle_mgr),
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time},
                        {"autostart": autostart},
                        {"node_names": ["map_server", "amcl"]}]),
    ])
