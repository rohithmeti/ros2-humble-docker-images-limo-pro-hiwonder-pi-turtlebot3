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
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from nav2_common.launch import ReplaceString
from launch.actions import ExecuteProcess as _HHExec


def launch_setup(context):
    compiled = os.environ.get("need_compile", "False")
    if compiled == "True":
        navigation_pkg = "/home/ros2_hiwonder/map2_tmp/hiwonder_navigation"
    else:
        navigation_pkg = "/home/ros2_hiwonder/map2_tmp/hiwonder_navigation"

    sim = LaunchConfiguration("sim", default="false").perform(context)
    use_sim_time = "true" if sim == "true" else "false"
    namespace_str = LaunchConfiguration("namespace", default="hiwonder2").perform(context).strip("/")
    use_namespace = "false" if namespace_str in ["", "/"] else "true"
    ns = "" if use_namespace == "false" else namespace_str
    frame_prefix = (ns + "_") if use_namespace == "true" else ""

    map_path = LaunchConfiguration(
        "map",
        default=os.path.join(navigation_pkg, "maps", "momap_cleaned.yaml"),
    ).perform(context)
    autostart = LaunchConfiguration("autostart", default="true")
    log_level = LaunchConfiguration("log_level", default="info")

    params_file_raw = os.path.join(navigation_pkg, "config", "nav2_params_mecanum.yaml")
    controller_file_raw = os.path.join(navigation_pkg, "config", "nav2_controller_mppi_mecanum.yaml")

    # Dynamic string replacements for namespace & frames
    configured_params = ReplaceString(
        source_file=params_file_raw,
        replacements={"FRAME_PREFIX": frame_prefix, "NS_PREFIX": ns},
    )

    configured_controller = ReplaceString(
        source_file=controller_file_raw,
        replacements={"FRAME_PREFIX": frame_prefix, "NS_PREFIX": ns},
    )

    remappings = [("/tf", "/tf"), ("/tf_static", "/tf_static")]

    container_name = "nav2_container"
    target_container = f"/{ns}/{container_name}" if use_namespace == "true" else f"/{container_name}"

    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
    ]

    # Composable Nav2 container (running directly under /{ns})
    nav2_container_node = Node(
        name=container_name,
        namespace=ns,
        package="rclcpp_components",
        executable="component_container_isolated",
        parameters=[configured_params, {"autostart": autostart}],
        arguments=["--ros-args", "--log-level", log_level],
        remappings=remappings,
        output="screen",
    )

    # Localization (AMCL + map_server) loaded into container
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_pkg, "launch", "include", "localization.launch.py")
        ),
        launch_arguments={
            "namespace": ns,
            "map": map_path,
            "params_file": configured_params,
            "use_sim_time": use_sim_time,
            "use_namespace": use_namespace,
        }.items(),
    )

    # Load Navigation nodes into the container
    load_nodes = LoadComposableNodes(
        target_container=target_container,
        composable_node_descriptions=[
            ComposableNode(
                package="nav2_controller",
                plugin="nav2_controller::ControllerServer",
                name="controller_server",
                namespace=ns,
                parameters=[configured_controller],
                remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
            ),
            ComposableNode(
                package="nav2_smoother",
                plugin="nav2_smoother::SmootherServer",
                name="smoother_server",
                namespace=ns,
                parameters=[configured_params],
                remappings=remappings,
            ),
            ComposableNode(
                package="nav2_planner",
                plugin="nav2_planner::PlannerServer",
                name="planner_server",
                namespace=ns,
                parameters=[configured_params],
                remappings=remappings,
            ),
            ComposableNode(
                package="nav2_behaviors",
                plugin="behavior_server::BehaviorServer",
                name="behavior_server",
                namespace=ns,
                parameters=[configured_params],
                remappings=remappings,
            ),
            ComposableNode(
                package="nav2_bt_navigator",
                plugin="nav2_bt_navigator::BtNavigator",
                name="bt_navigator",
                namespace=ns,
                parameters=[configured_params],
                remappings=remappings,
            ),
            ComposableNode(
                package="nav2_waypoint_follower",
                plugin="nav2_waypoint_follower::WaypointFollower",
                name="waypoint_follower",
                namespace=ns,
                parameters=[configured_params],
                remappings=remappings,
            ),
            ComposableNode(
                package="nav2_velocity_smoother",
                plugin="nav2_velocity_smoother::VelocitySmoother",
                name="velocity_smoother",
                namespace=ns,
                parameters=[configured_params],
                remappings=remappings + [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel_hold_in")],
            ),
            ComposableNode(
                package="nav2_lifecycle_manager",
                plugin="nav2_lifecycle_manager::LifecycleManager",
                name="lifecycle_manager_navigation",
                namespace=ns,
                parameters=[{
                    "use_sim_time": False,
                    "autostart": autostart,
                    "node_names": lifecycle_nodes,
                }],
            ),
        ],
    )

    stdout_linebuf_envvar = SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1")

    # Delay loading nodes by 2.0s so container service is fully ready
    delayed_load_actions = TimerAction(
        period=2.0,
        actions=[
            localization_launch,
            load_nodes,
        ],
    )

    # ACCURACY 2026-12-14: yaw hold for the heading lock (smoother output -> + wz correction -> cmd_vel)
    heading_hold = _HHExec(cmd=["python3", "/home/ros2_hiwonder/map2_tmp/heading_hold.py", "--ns", ns, "--lock-deg", "-19.5"],
                           output="screen", name="heading_hold")
    group = GroupAction([
        stdout_linebuf_envvar,
        nav2_container_node,
        delayed_load_actions,
        heading_hold,
    ])

    return [group]


def generate_launch_description():
    pkg = "/home/ros2_hiwonder/map2_tmp/hiwonder_navigation"
    default_map = os.path.join(pkg, "maps", "momap_cleaned.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="hiwonder2", description="Robot namespace"),
        DeclareLaunchArgument("map", default_value=default_map, description="Map YAML file"),
        DeclareLaunchArgument("sim", default_value="false", description="Simulation mode"),
        DeclareLaunchArgument("autostart", default_value="true", description="Autostart Nav2 nodes"),
        DeclareLaunchArgument("log_level", default_value="info", description="Logging level"),
        OpaqueFunction(function=launch_setup),
    ])


if __name__ == "__main__":
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
