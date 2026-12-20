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
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    params_file = LaunchConfiguration("params_file")
    bt_xml_file = LaunchConfiguration("bt_xml_file")
    bt_through_xml_file = LaunchConfiguration("bt_through_xml_file")
    use_lifecycle_mgr = LaunchConfiguration("use_lifecycle_mgr")
    map_subscribe_transient_local = LaunchConfiguration("map_subscribe_transient_local")

    remappings = []

    param_substitutions = {
        "use_sim_time": use_sim_time,
        "bt_xml_filename": bt_xml_file,
        "default_nav_to_pose_bt_xml": bt_xml_file,
        "default_nav_through_poses_bt_xml": bt_through_xml_file,
        "autostart": autostart,
        "map_subscribe_transient_local": map_subscribe_transient_local}
    
    configured_params = RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True)

    return LaunchDescription([
        DeclareLaunchArgument(
            "namespace", default_value="",
            description="Top-level namespace"),

        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="Use simulation (Gazebo) clock if true"),

        DeclareLaunchArgument(
            "autostart", default_value="true",
            description="Automatically startup the nav2 stack"),

        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(bringup_dir, "param", "navigation2.yaml"),
            description="Full path to the ROS2 parameters file to use"),
        
        DeclareLaunchArgument(
            "bt_xml_file",
            default_value=os.path.join(
                get_package_share_directory("nav2_bt_navigator"),
                "behavior_trees", "navigate_to_pose_w_replanning_and_recovery.xml"),
            description="Full path to the behavior tree xml file to use"),

        DeclareLaunchArgument(
            "bt_through_xml_file",
            default_value=os.path.join(
                get_package_share_directory("nav2_bt_navigator"),
                "behavior_trees", "navigate_through_poses_w_replanning_and_recovery.xml"),
            description="Full path to the navigate-through-poses BT xml file"),

        DeclareLaunchArgument(
            "use_lifecycle_mgr", default_value="true",
            description="Whether to launch the lifecycle manager"),

        DeclareLaunchArgument(
            "map_subscribe_transient_local", default_value="false",
            description="Whether to set the map subscriber QoS to transient local"),

        Node(
            package="nav2_controller",
            executable="controller_server",
            output="screen",
            parameters=[configured_params],
            remappings=remappings),

        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[configured_params],
            remappings=remappings),

        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[configured_params],
            remappings=remappings),

        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[configured_params],
            remappings=remappings),

        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            parameters=[configured_params],
            remappings=remappings),

        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[configured_params],
            remappings=remappings),
        
        Node(
            condition=IfCondition(use_lifecycle_mgr),
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time},
                        {"autostart": autostart},
                        {"node_names": ["controller_server",
                                        "planner_server",
                                        "behavior_server",
                                        "bt_navigator",
                                        "waypoint_follower",
                                        "velocity_smoother"]}]),
    ])
