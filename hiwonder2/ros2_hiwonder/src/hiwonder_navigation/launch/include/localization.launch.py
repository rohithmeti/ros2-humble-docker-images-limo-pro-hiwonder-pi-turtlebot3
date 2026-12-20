import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchService
from launch import LaunchDescription
from launch_ros.actions import LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, OpaqueFunction

def launch_setup(context):
    # Get the launch directory
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    container_name = LaunchConfiguration('container_name')
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file').perform(context)
    use_namespace = LaunchConfiguration('use_namespace').perform(context)
    container_name_full = ('/', namespace, '/', container_name)

    # 2026-09-14: the two keepout servers are lifecycle nodes and must be
    # managed, in this order - the mask and its info have to be published
    # and active BEFORE amcl/costmaps come up, or the filters start blind.
    lifecycle_nodes = ['map_server', 'filter_mask_server',
                       'costmap_filter_info_server', 'amcl']
    keepout_mask_yaml = os.path.join(
        get_package_share_directory('hiwonder_navigation'),
        'maps', 'caarlab_hall_keepout.yaml')

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [('tf', '/tf'), ('tf_static', '/tf_static')]

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1')

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace')

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        description='Full path to map yaml file to load')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value='/home/ros2_hiwonder/install/hiwonder_navigation/share/hiwonder_navigation/config/nav2_params.yaml',
        description='Full path to the ROS2 parameters file to use for all launched nodes')

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack')

    declare_container_name_cmd = DeclareLaunchArgument(
        'container_name', default_value='nav2_container',
        description='the name of conatiner that nodes will load in if use composition')

    declare_use_namespace_cmd = DeclareLaunchArgument(
        'use_namespace', default_value='false')

    load_composable_nodes = LoadComposableNodes(
        target_container=container_name_full,
        composable_node_descriptions=[
            ComposableNode(
                package='nav2_map_server',
                plugin='nav2_map_server::MapServer',
                name='map_server', namespace=namespace,
                parameters=[params_file, {'use_sim_time': use_sim_time, 'yaml_filename': map_yaml_file}],
                remappings=remappings),
            # --- keepout filter (mirrors limo2_navigation.launch.py) ---
            ComposableNode(
                package='nav2_map_server',
                plugin='nav2_map_server::MapServer',
                name='filter_mask_server', namespace=namespace,
                parameters=[{'use_sim_time': use_sim_time,
                             'yaml_filename': keepout_mask_yaml,
                             'topic_name': 'keepout_filter_mask',
                             'frame_id': 'map'}],
                remappings=remappings),
            ComposableNode(
                package='nav2_map_server',
                plugin='nav2_map_server::CostmapFilterInfoServer',
                name='costmap_filter_info_server', namespace=namespace,
                # mask_topic is ABSOLUTE and built from the namespace substitution:
                # this same file runs on hiwonder1 and hiwonder2, so it must not be
                # hardcoded the way the Limo launch hardcodes /limo2/.
                parameters=[{'use_sim_time': use_sim_time,
                             'type': 0,
                             'filter_info_topic': 'costmap_filter_info',
                             'mask_topic': ['/', namespace, '/keepout_filter_mask'],
                             'base': 0.0,
                             'multiplier': 1.0}],
                remappings=remappings),
            ComposableNode(
                package='nav2_amcl',
                plugin='nav2_amcl::AmclNode',
                name='amcl', namespace=namespace,
                parameters=[params_file, {'use_sim_time': use_sim_time}],
                remappings=remappings),
            ComposableNode(
                package='nav2_lifecycle_manager',
                plugin='nav2_lifecycle_manager::LifecycleManager',
                name='lifecycle_manager_localization', namespace=namespace,
                parameters=[{'use_sim_time': use_sim_time,
                             'autostart': autostart,
                             'node_names': lifecycle_nodes}]),
        ],
    )

    return [
        stdout_linebuf_envvar,
        declare_namespace_cmd,
        declare_use_namespace_cmd,
        declare_map_yaml_cmd,
        declare_use_sim_time_cmd,
        declare_params_file_cmd,
        declare_autostart_cmd,
        declare_container_name_cmd,
        load_composable_nodes,
    ]

def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function = launch_setup)
    ])

if __name__ == '__main__':
    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()

