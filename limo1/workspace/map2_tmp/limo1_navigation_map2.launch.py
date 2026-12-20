# TEMPORARY map2 (momap) test copy of limo1_navigation.launch.py - 2026-12-13. Original untouched.
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node, SetRemap, PushRosNamespace


def generate_launch_description():
    bringup_dir = get_package_share_directory("limo_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    namespace = LaunchConfiguration("namespace")
    map_yaml_file = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    bt_xml_file = LaunchConfiguration("bt_xml_file")
    autostart = LaunchConfiguration("autostart")

    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="limo1",
        description="Top-level namespace")
    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value="/workspace/map2_tmp/momap_cleaned.yaml",
        description="Full path to map yaml file to load")
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true")

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value="/workspace/map2_tmp/navigation2_map2.yaml",
        description="Full path to the ROS2 parameters file to use for all launched nodes")
    declare_bt_xml_cmd = DeclareLaunchArgument(
        "bt_xml_file",
        default_value=os.path.join(
            get_package_share_directory("nav2_bt_navigator"),
            "behavior_trees", "navigate_to_pose_w_replanning_and_recovery.xml"),
        description="Full path to the behavior tree xml file to use")
    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart", default_value="true",
        description="Automatically startup the nav2 stack")

    start_navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "limo_navigation.launch.py")),
        launch_arguments={"namespace": namespace,
                          "use_sim_time": use_sim_time,
                          "autostart": autostart,
                          "params_file": params_file,
                          "bt_xml_file": bt_xml_file,
                          "use_lifecycle_mgr": "false",
                          "map_subscribe_transient_local": "true"}.items())

    start_localization_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "limo_localization.launch.py")),
        launch_arguments={"namespace": namespace,
                          "map": map_yaml_file,
                          "use_sim_time": use_sim_time,
                          "autostart": autostart,
                          "params_file": params_file,
                          "use_lifecycle_mgr": "false"}.items())
                          

    # Keepout Filter Nodes
    filter_mask_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='filter_mask_server',
        output='screen',
        parameters=[{'yaml_filename': '/workspace/map2_tmp/momap_cleaned_keepout.yaml'},
                    {'topic_name': 'keepout_filter_mask'},
                    {'frame_id': 'map'},
                    {'use_sim_time': use_sim_time}]
    )

    costmap_filter_info_server = Node(
        package='nav2_map_server',
        executable='costmap_filter_info_server',
        name='costmap_filter_info_server',
        output='screen',
        parameters=[{'type': 0},
                    {'filter_info_topic': 'costmap_filter_info'},
                    {'mask_topic': '/limo1/keepout_filter_mask'},
                    {'base': 0.0},
                    {'multiplier': 1.0},
                    {'use_sim_time': use_sim_time}]
    )

    start_lifecycle_manager_cmd = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time},
                    {"autostart": autostart},
                    {"node_names": ["map_server",
                                    "filter_mask_server",
                                    "costmap_filter_info_server",
                                    "amcl",
                                    "controller_server",
                                    "planner_server",
                                    "behavior_server",
                                    "bt_navigator",
                                    "waypoint_follower",
                                    "velocity_smoother"]}])

    # CREATE A GROUP TO APPLY REMAPPINGS TO ALL NAV2 NODES
    nav_group = GroupAction([
        # Namespace comes from the 'namespace' launch argument (default: limo1)
        # rather than a hardcoded literal, so this file stays correct if reused.
        PushRosNamespace(namespace),
        # Nav2 outputs to cmd_vel_smoothed (since velocity_smoother is active), route it to your chassis
        # Route your lidar and odom to Nav2
        
        filter_mask_server,
        costmap_filter_info_server,
        start_lifecycle_manager_cmd,
        start_localization_cmd,
        start_navigation_cmd
    ])

    # 2026-12-13 TEMP map2: second (small, built-in) lidar -> /limo1/scan2, obstacle source for both costmaps.
    # Mount fitted against the map (87 % of points within 7 cm of a wall): x 0.00, y -0.07, yaw 171 deg in limo1_base_link.
    scan2_driver = Node(
        package="ydlidar_ros2_driver", executable="ydlidar_ros2_driver_node", name="ydlidar_scan2",
        namespace="limo1", output="screen", emulate_tty=True,
        parameters=["/workspace/map2_tmp/tmini_scan2.yaml"],
        remappings=[("scan", "/limo1/scan2")])
    scan2_tf = Node(
        package="tf2_ros", executable="static_transform_publisher", name="limo1_laser2_tf",
        arguments=["--x", "0.0", "--y", "-0.07", "--z", "0.10", "--yaw", "2.9845", "--pitch", "0", "--roll", "0",
                   "--frame-id", "limo1_base_link", "--child-frame-id", "limo1_laser2_frame"])

    ld = LaunchDescription()
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_bt_xml_cmd)
    
    # Add the group instead of the individual commands
    ld.add_action(nav_group)
    ld.add_action(scan2_driver)
    ld.add_action(scan2_tf)
    
    return ld

if __name__ == "__main__":
    generate_launch_description()
