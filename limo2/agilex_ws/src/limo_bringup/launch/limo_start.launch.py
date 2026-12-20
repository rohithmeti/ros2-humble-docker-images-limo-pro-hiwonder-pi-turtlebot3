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

    namespace = LaunchConfiguration('namespace', default='limo2')
    declare_namespace = DeclareLaunchArgument(
        name='namespace',
        default_value='limo2',
        description='Top-level namespace of the robot'
    )

    port_name = DeclareLaunchArgument(name='port_name', default_value='ttyTHS1')
    odom_topic_name = DeclareLaunchArgument(name='odom_topic_name', default_value='odom')
    open_rviz = DeclareLaunchArgument(name='open_rviz', default_value='false')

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
            # not publish it too, otherwise the transform flips between raw wheel
            # odometry and the filtered estimate, which defeats the EKF and jitters AMCL.
            'pub_odom_tf': 'False',
        }.items()
    )

    # Lidar — explicit TG.yaml (the working config: /dev/ttyUSB1, 512000, TG30)
    ydlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ydlidar_ros_dir, 'launch', 'ydlidar_launch.py'))
    )

    # NOTE (2026-09-13): relay.py RETIRED on Limo 2 (Limo 1 retired it 2026-09-09).
    # Its three legs and how each was replaced:
    #   scan : /limo2_scan -> /limo2/scan  (BEST_EFFORT -> RELIABLE). Replaced by a
    #          direct remap in ydlidar_launch.py, which now publishes /limo2/scan.
    #          The QoS "upgrade" was harmful anyway: RELIABLE on a 10 Hz lidar
    #          retransmits STALE scans instead of dropping them.
    #   odom : /limo2_odom -> /limo2/odom. Pure duplication, and it carried RAW
    #          wheel odom (never the EKF). Replaced by the limo_base remap.
    #   cmd  : /limo2/cmd_vel_smoothed -> /limo2_cmd_vel. Replaced by a direct
    #          remap on limo_base (standard Nav2 pattern: the base subscribes to
    #          the velocity smoother's output).
    # It also doubled scan bandwidth by publishing the same sensor under two names,
    # and as a bare `python3 /workspace/relay.py` it survived ROS-path kill patterns,
    # so a second copy could start on the next launch -> /limo2/scan at 20 Hz with
    # 2 publishers, double-feeding AMCL.

    # Static TFs
    # NOTE (2026-09-06): base_link_to_laser_tf REMOVED from here — it was a duplicate/
    # conflicting publisher racing against ydlidar_ros2_driver's own static_tf_pub_laser
    # (in ydlidar_launch.py) for the same limo2_base_link -> limo2_laser_frame transform,
    # with a different translation. Removed so there's a single authoritative source.

    # NOTE (2026-09-06): base_link_to_camera_tf REMOVED. It published
    # <ns>_base_link -> <ns>_camera_link at (0.18, 0, 0.18), duplicating the camera
    # that the URDF already defines as <ns>_depth_camera_link at (0.084, 0, 0.30).
    # The URDF owns the camera frame now (see limo_description_tf.launch.py).
    # NOTE: the URDF's z=0.30 is still UNVERIFIED and looks too high; measure it.

    # NOTE (2026-09-06): base_link_to_imu_tf REMOVED. It published
    # <ns>_base_link -> <ns>_imu_link at (0, 0, 0), which CONFLICTED with the URDF
    # (published by robot_state_publisher) placing the same pair at (0, 0, -0.10).
    # Two publishers of one parent->child pair is invalid; the URDF owns this frame.

    # ALL robot TF frames come from the URDF via this include (single source of truth).
    # It runs robot_state_publisher (+ joint_state_publisher for the wheel joints) and
    # replaces the inline RSP and the hand-written static_transform_publisher nodes
    # that used to live in this file.
    limo_bringup_dir = get_package_share_directory('limo_bringup')
    description_tf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(limo_bringup_dir, 'launch', 'limo_description_tf.launch.py')),
        launch_arguments={'namespace': namespace}.items()
    )

    # AprilTag pipeline (2026-10-14): Dabai DC1 colour camera -> GPU rectify -> GPU AprilTag,
    # one component container. Off by default; limo2_dds.sh APRILTAG=1 passes use_apriltag:=true.
    # Publishes /<ns>/tag_detections; tag frames hang off <ns>_camera_optical_frame (URDF).
    use_apriltag = DeclareLaunchArgument(name='use_apriltag', default_value='false')
    tag_size = DeclareLaunchArgument(name='tag_size', default_value='0.040',
                                     description='AprilTag black-square edge, metres')
    apriltag_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(limo_bringup_dir, 'launch', 'limo2_apriltag.launch.py')),
        launch_arguments={'namespace': namespace,
                          'tag_size': LaunchConfiguration('tag_size')}.items(),
        condition=launch.conditions.IfCondition(LaunchConfiguration('use_apriltag'))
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
        limo_base_launch,
        ydlidar_launch,
        rviz_node,
        description_tf_launch,
        use_apriltag,
        tag_size,
        apriltag_launch,
    ])


if __name__ == '__main__':
    generate_launch_description()
