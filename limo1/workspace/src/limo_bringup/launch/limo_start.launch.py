# limo_start.launch.py — Humble container version (TG30 lidar via TG.yaml)
import os
import launch
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    namespace = LaunchConfiguration('namespace', default='limo1')
    declare_namespace = DeclareLaunchArgument(
        name='namespace',
        default_value='limo1',
        description='Top-level namespace of the robot'
    )

    port_name = DeclareLaunchArgument(name='port_name', default_value='ttyTHS0')
    odom_topic_name = DeclareLaunchArgument(name='odom_topic_name', default_value='odom')
    open_rviz = DeclareLaunchArgument(name='open_rviz', default_value='false')
    pub_odom_tf = DeclareLaunchArgument(name="pub_odom_tf", default_value="False")
    model_arg = DeclareLaunchArgument(name="model", default_value="limo_four_diff.xacro", description="URDF model xacro")

    ydlidar_ros_dir = get_package_share_directory('ydlidar_ros2_driver')
    limo_base_dir = get_package_share_directory('limo_base')

    # Chassis driver
    limo_base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(limo_base_dir, 'launch', 'limo_base.launch.py')),
        launch_arguments={
            'port_name': LaunchConfiguration('port_name'),
            'odom_topic_name': LaunchConfiguration('odom_topic_name'),
            # TF ownership (2026-09-06): the EKF (robot_localization, publish_tf: true)
            # is the SOLE publisher of <ns>_odom -> <ns>_base_footprint. limo_base must
            # not publish it too, or the transform flips between raw wheel odometry and
            # the filtered estimate, defeating the EKF and jittering AMCL.
            'pub_odom_tf': 'False',
        }.items()
    )

    # Lidar — explicit TG.yaml (the working config: /dev/ttyUSB1, 512000, TG30)
    ydlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ydlidar_ros_dir, 'launch', 'ydlidar_launch.py'))
    )

    # Sensor Relay Node (bridges best-effort lidar scan/odom to reliable topics)
    # NOTE (2026-09-09): relay.py RETIRED. Its three legs were:
    #   scan : /limo1_scan -> /limo1/scan  (BEST_EFFORT -> RELIABLE). Pointless:
    #          AMCL subscribes BEST_EFFORT, and RELIABLE is the WRONG QoS for a
    #          10 Hz lidar over wifi (retransmits stale scans). ydlidar now
    #          publishes /limo1/scan directly.
    #   odom : /limo1_odom -> /limo1/odom  (RELIABLE -> RELIABLE): no conversion at
    #          all, pure duplication, and it carried RAW wheel odom (never the EKF).
    #   cmd  : /limo1/cmd_vel_smoothed -> /limo1_cmd_vel: replaced by a direct remap
    #          on limo_base (standard Nav2 pattern: base listens to cmd_vel_smoothed).

    # Static TFs
    # NOTE (2026-09-06): base_link_to_laser_tf REMOVED from here — it was a duplicate/
    # conflicting publisher racing against ydlidar_ros2_driver's own static_tf_pub_laser
    # (in ydlidar_launch.py) for the same limo1_base_link -> limo1_laser_frame transform,
    # with a different translation. Removed so there's a single authoritative source
    # (same fix applied to Limo 2).

    # NOTE (2026-09-06): base_link_to_camera_tf REMOVED. It published
    # <ns>_base_link -> <ns>_camera_link at (0.18, 0, 0.18), duplicating the camera
    # the URDF already defines as <ns>_depth_camera_link at (0.084, 0, 0.30).
    # The URDF owns the camera frame now. NOTE: that z=0.30 is UNVERIFIED.

    # NOTE (2026-09-06): base_link_to_imu_tf REMOVED. It published
    # <ns>_base_link -> <ns>_imu_link at (0, 0, 0), CONFLICTING with the URDF
    # (via robot_state_publisher) which places the same pair at (0, 0, -0.10).
    # Two publishers of one parent->child pair is invalid; the URDF owns it.

    # ALL robot TF frames come from the URDF via this include (single source of truth).
    # Runs robot_state_publisher (+ joint_state_publisher for the wheel joints) and
    # replaces the inline RSP and the hand-written static_transform_publisher nodes.
    limo_bringup_dir = get_package_share_directory('limo_bringup')
    description_tf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(limo_bringup_dir, 'launch', 'limo_description_tf.launch.py')),
        launch_arguments={'namespace': namespace, 'model': LaunchConfiguration('model')}.items()
    )

    rviz_node = Node(
        package='rviz2',
        name='rviz2',
        executable='rviz2',
        condition=launch.conditions.IfCondition(LaunchConfiguration('open_rviz'))
    )

    return LaunchDescription([
        declare_namespace,
        port_name,
        odom_topic_name,
        open_rviz,
        pub_odom_tf,
        model_arg,
        limo_base_launch,
        ydlidar_launch,
        rviz_node,
        description_tf_launch,
    ])


if __name__ == '__main__':
    generate_launch_description()
